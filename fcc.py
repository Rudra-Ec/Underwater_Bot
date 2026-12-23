#!/usr/bin/env python3
"""Calibrate the front camera with multi-size checkerboard detection.

Automatically detects 7x6, 7x7, 8x6, 8x7, and 8x8 inner-corner checkerboards,
renders an environment-adaptive bounding box, and runs proxy-accelerated
detection for low latency and low CPU load on Radxa boards at high resolution.

Live capture (press SPACE to save a detected view, C to calibrate, Q to quit):
    python3 calibration/front_camera/fcc.py --width 1920 --height 1080

Calibrate from images captured earlier:
    python3 calibration/front_camera/fcc.py --images calibration/front_camera/images
"""
from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import logging
import sys
import threading
import time
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

# Prevent OpenCV thread-pool contention across big.LITTLE cores on Radxa SoCs
cv2.setUseOptimized(True)
cv2.setNumThreads(2)

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from calibration.bottom_camera.bcc import image_files, save_calibration  # noqa: E402
from src.camera.v4l2_capture import V4L2Camera  # noqa: E402
from src.common.config import REPO_ROOT, load_config  # noqa: E402

log = logging.getLogger("front_camera_calibration")

DEFAULT_PATTERNS: list[tuple[int, int]] = [
    (7, 6),
    (7, 7),
    (8, 6),
    (8, 7),
    (8, 8),
]

DETECT_FLAGS = (
    cv2.CALIB_CB_ADAPTIVE_THRESH
    | cv2.CALIB_CB_NORMALIZE_IMAGE
    | cv2.CALIB_CB_FAST_CHECK
)

SUBPIX_CRITERIA = (
    cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
    30,
    0.001,
)

_FRAME_ATTR_CANDIDATES = ("image", "bgr", "frame", "data", "array", "img", "pixels", "mat")
_cached_frame_attr: str | None = None


def parse_patterns(raw: str) -> list[tuple[int, int]]:
    """Parse comma-separated WxH inner-corner patterns (e.g. '7x6,7x7,8x6')."""
    patterns: list[tuple[int, int]] = []
    for token in raw.split(","):
        token = token.strip().lower()
        if not token:
            continue
        parts = token.split("x")
        if len(parts) != 2:
            raise ValueError(f"Invalid pattern '{token}'; expected format WxH (e.g. 8x6)")
        cols, rows = int(parts[0]), int(parts[1])
        if cols < 2 or rows < 2:
            raise ValueError(f"Pattern '{token}' must have at least 2x2 inner corners")
        if (cols, rows) not in patterns:
            patterns.append((cols, rows))
    if not patterns:
        raise ValueError("At least one checkerboard pattern must be specified")
    return patterns


def _unwrap_frame(obj: object) -> np.ndarray | None:
    """Extract a BGR ndarray from a raw array, (ok, frame) tuple, or Frame object."""
    global _cached_frame_attr
    if obj is None:
        return None
    if isinstance(obj, np.ndarray):
        return obj
    if isinstance(obj, tuple):
        if len(obj) == 2 and isinstance(obj[0], (bool, np.bool_)):
            return _unwrap_frame(obj[1]) if obj[0] else None
        for item in obj:
            arr = _unwrap_frame(item)
            if arr is not None:
                return arr
        return None

    if _cached_frame_attr is not None:
        val = getattr(obj, _cached_frame_attr, None)
        return val if isinstance(val, np.ndarray) else None

    for attr in _FRAME_ATTR_CANDIDATES:
        val = getattr(obj, attr, None)
        if isinstance(val, np.ndarray):
            _cached_frame_attr = attr
            log.info("Unwrapping %s via .%s", type(obj).__name__, attr)
            return val

    for attr in dir(obj):
        if attr.startswith("_"):
            continue
        try:
            val = getattr(obj, attr)
        except Exception:
            continue
        if isinstance(val, np.ndarray):
            _cached_frame_attr = attr
            log.info("Unwrapping %s via .%s", type(obj).__name__, attr)
            return val

    for attr in _FRAME_ATTR_CANDIDATES:
        if hasattr(obj, attr) and getattr(obj, attr) is None:
            return None

    public_attrs = [a for a in dir(obj) if not a.startswith("_")]
    raise TypeError(
        f"Cannot extract image ndarray from {type(obj).__name__}; attributes: {public_attrs}"
    )


def _read_camera_frame(camera: V4L2Camera) -> np.ndarray | None:
    """Read a BGR numpy array from V4L2Camera regardless of wrapper type."""
    return _unwrap_frame(camera.read())


def detect_checkerboard(
    gray_full: np.ndarray,
    patterns: Sequence[tuple[int, int]],
    clahe: cv2.CLAHE,
    detect_width: int = 800,
) -> tuple[tuple[int, int] | None, np.ndarray | None]:
    """Detect any candidate checkerboard on a CLAHE proxy, then refine at full res."""
    h, w = gray_full.shape[:2]
    if w > detect_width:
        scale = detect_width / float(w)
        proxy_h = max(1, int(round(h * scale)))
        gray_proxy = cv2.resize(
            gray_full, (detect_width, proxy_h), interpolation=cv2.INTER_LINEAR
        )
        inv_x = w / float(detect_width)
        inv_y = h / float(proxy_h)
    else:
        gray_proxy = gray_full
        inv_x = 1.0
        inv_y = 1.0

    # Local contrast normalization stabilizes detection in dark, shadowed, or glared scenes
    enhanced = clahe.apply(gray_proxy)

    win = max(5, min(15, w // 120))
    for pattern in patterns:
        found, corners_small = cv2.findChessboardCorners(
            enhanced, pattern, DETECT_FLAGS
        )
        if found and corners_small is not None:
            # Normalize to (N, 1, 2) float32 across OpenCV 4.x / 4.10+ bindings
            corners_full = (
                np.asarray(corners_small, dtype=np.float32).reshape(-1, 1, 2).copy()
            )
            corners_full[:, 0, 0] *= inv_x
            corners_full[:, 0, 1] *= inv_y
            cv2.cornerSubPix(
                gray_full,
                corners_full,
                (win, win),
                (-1, -1),
                SUBPIX_CRITERIA,
            )
            corners_full = np.asarray(corners_full, dtype=np.float32).reshape(-1, 1, 2)
            return pattern, corners_full

    return None, None


def draw_detection_overlay(
    frame: np.ndarray,
    pattern: tuple[int, int],
    corners: np.ndarray,
) -> None:
    """Draw inner corners, oriented quad, axis-aligned bounding box, and label."""
    cols, rows = pattern
    h, w = frame.shape[:2]
    corners_3d = np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2)
    pts = corners_3d.reshape(-1, 2)

    # 1. Inner corner skeleton
    cv2.drawChessboardCorners(frame, pattern, corners_3d, True)

    # 2. Perspective-accurate oriented quadrilateral around the outer corners
    quad = np.array(
        [pts[0], pts[cols - 1], pts[-1], pts[-cols]],
        dtype=np.int32,
    ).reshape((-1, 1, 2))
    cv2.polylines(frame, [quad], isClosed=True, color=(0, 255, 110), thickness=2)

    # 3. Padded axis-aligned bounding box with high-contrast corner brackets
    x, y, bw, bh = cv2.boundingRect(pts)
    pad = max(10, int(0.04 * max(bw, bh)))
    x1 = max(0, x - pad)
    y1 = max(0, y - pad)
    x2 = min(w - 1, x + bw + pad)
    y2 = min(h - 1, y + bh + pad)

    box_color = (0, 215, 255)
    cv2.rectangle(frame, (x1, y1), (x2, y2), box_color, 2)

    # Thick corner ticks for visibility in bright or cluttered backgrounds
    tick = max(14, min(28, (x2 - x1) // 6))
    for cx, cy, dx, dy in (
        (x1, y1, 1, 1),
        (x2, y1, -1, 1),
        (x1, y2, 1, -1),
        (x2, y2, -1, -1),
    ):
        cv2.line(frame, (cx, cy), (cx + dx * tick, cy), (0, 255, 110), 4)
        cv2.line(frame, (cx, cy), (cx, cy + dy * tick), (0, 255, 110), 4)

    # 4. High-contrast label pill above bounding box
    label = f"Board {cols}x{rows} ({cols + 1}x{rows + 1} sq)"
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = max(0.55, min(0.85, w / 1600.0))
    thickness = 2
    (tw, th), baseline = cv2.getTextSize(label, font, font_scale, thickness)
    pill_y2 = max(th + baseline + 8, y1 - 4)
    pill_y1 = max(0, pill_y2 - th - baseline - 8)
    pill_x2 = min(w - 1, x1 + tw + 14)

    cv2.rectangle(frame, (x1, pill_y1), (pill_x2, pill_y2), (20, 20, 20), -1)
    cv2.rectangle(frame, (x1, pill_y1), (pill_x2, pill_y2), box_color, 1)
    cv2.putText(
        frame,
        label,
        (x1 + 7, pill_y2 - baseline - 4),
        font,
        font_scale,
        (255, 255, 255),
        thickness,
        cv2.LINE_AA,
    )


class _AsyncDetector:
    """Single-slot latest-frame worker: eliminates queue latency on Radxa."""

    def __init__(self, patterns: Sequence[tuple[int, int]], detect_width: int) -> None:
        self._patterns = list(patterns)
        self._detect_width = detect_width
        self._clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

        self._lock = threading.Lock()
        self._wakeup = threading.Event()
        self._stop = threading.Event()

        self._pending_gray: np.ndarray | None = None
        self._pending_seq: int = 0

        self._result_seq: int = -1
        self._result_pattern: tuple[int, int] | None = None
        self._result_corners: np.ndarray | None = None

        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def submit(self, seq: int, gray_full: np.ndarray) -> None:
        with self._lock:
            self._pending_seq = seq
            self._pending_gray = gray_full
        self._wakeup.set()

    def latest(self) -> tuple[int, tuple[int, int] | None, np.ndarray | None]:
        with self._lock:
            return self._result_seq, self._result_pattern, self._result_corners

    def _run(self) -> None:
        while not self._stop.is_set():
            self._wakeup.wait(timeout=0.05)
            self._wakeup.clear()

            with self._lock:
                if self._pending_gray is None:
                    continue
                seq = self._pending_seq
                gray = self._pending_gray
                self._pending_gray = None

            pattern, corners = detect_checkerboard(
                gray,
                self._patterns,
                self._clahe,
                detect_width=self._detect_width,
            )

            with self._lock:
                self._result_seq = seq
                self._result_pattern = pattern
                self._result_corners = corners
                # Prioritize the active board size on subsequent frames (1 check vs 5)
                if pattern is not None and self._patterns[0] != pattern:
                    self._patterns.remove(pattern)
                    self._patterns.insert(0, pattern)

    def stop(self) -> None:
        self._stop.set()
        self._wakeup.set()
        self._thread.join(timeout=1.0)


def capture_views(
    camera: V4L2Camera,
    patterns: Sequence[tuple[int, int]],
    capture_dir: Path,
    min_views: int,
    camera_label: str = "Front camera",
    detect_width: int = 800,
    preview_width: int = 1280,
) -> list[tuple[Path, tuple[int, int], np.ndarray, tuple[int, int]]]:
    """Capture full-resolution checkerboard views with low-latency overlay."""
    out_dir = capture_dir if capture_dir.is_absolute() else REPO_ROOT / capture_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    window_name = f"{camera_label} Calibration"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

    detector = _AsyncDetector(patterns, detect_width=detect_width)
    sync_clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    io_pool = ThreadPoolExecutor(max_workers=1)

    saved_views: list[tuple[Path, tuple[int, int], np.ndarray, tuple[int, int]]] = []
    frame_seq = 0
    flash_until = 0.0

    try:
        while True:
            frame = _read_camera_frame(camera)
            if frame is None:
                continue

            frame_seq += 1
            h, w = frame.shape[:2]
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            detector.submit(frame_seq, gray)

            det_seq, det_pattern, det_corners = detector.latest()
            has_recent_lock = (
                det_pattern is not None
                and det_corners is not None
                and (frame_seq - det_seq) <= 4
            )

            # Downscale preview copy if camera runs at >=2K/4K so cv2.imshow stays fast
            if w > preview_width:
                p_scale = preview_width / float(w)
                vis = cv2.resize(
                    frame,
                    (preview_width, int(round(h * p_scale))),
                    interpolation=cv2.INTER_LINEAR,
                )
                scale_back = p_scale
            else:
                vis = frame.copy()
                scale_back = 1.0

            if has_recent_lock and det_pattern is not None and det_corners is not None:
                draw_detection_overlay(vis, det_pattern, det_corners * scale_back)

            # HUD status bar
            now = time.monotonic()
            status_color = (0, 255, 110) if len(saved_views) >= min_views else (0, 215, 255)
            hud = (
                f"{camera_label} {w}x{h} | Views: {len(saved_views)}/{min_views} | "
                f"[SPACE] Capture  [C] Calibrate  [Q] Quit"
            )
            cv2.rectangle(vis, (0, 0), (vis.shape[1], 36), (18, 18, 18), -1)
            cv2.putText(
                vis,
                hud,
                (12, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                status_color,
                2,
                cv2.LINE_AA,
            )

            if now < flash_until:
                cv2.rectangle(
                    vis,
                    (0, 0),
                    (vis.shape[1] - 1, vis.shape[0] - 1),
                    (0, 255, 110),
                    8,
                )

            cv2.imshow(window_name, vis)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), ord("Q"), 27):
                return []

            if key == ord(" "):
                # Run exact synchronous refinement on the captured frame so corners match 1:1
                exact_pat, exact_corners = detect_checkerboard(
                    gray, patterns, sync_clahe, detect_width=detect_width
                )
                if exact_pat is None or exact_corners is None:
                    log.warning("No checkerboard locked on current frame; view skipped")
                    continue

                ts = int(time.time() * 1000)
                img_path = (
                    out_dir
                    / f"view_{len(saved_views):02d}_{exact_pat[0]}x{exact_pat[1]}_{ts}.png"
                )
                # Write clean full-res image asynchronously to avoid eMMC/SD stall
                io_pool.submit(cv2.imwrite, str(img_path), frame.copy())
                saved_views.append((img_path, exact_pat, exact_corners, (w, h)))
                flash_until = time.monotonic() + 0.18
                log.info(
                    "Captured view %d (%dx%d inner corners) -> %s",
                    len(saved_views),
                    exact_pat[0],
                    exact_pat[1],
                    img_path.name,
                )

            elif key in (ord("c"), ord("C")):
                if len(saved_views) < min_views:
                    log.warning(
                        "Need at least %d views before calibrating (currently %d)",
                        min_views,
                        len(saved_views),
                    )
                    continue
                return saved_views
    finally:
        detector.stop()
        io_pool.shutdown(wait=True)
        cv2.destroyAllWindows()


def _make_object_points(pattern: tuple[int, int], square_size: float) -> np.ndarray:
    cols, rows = pattern
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_size)
    return objp


def calibrate_from_views(
    views: Sequence[tuple[Path, tuple[int, int], np.ndarray, tuple[int, int]]],
    square_size: float,
    min_views: int,
) -> tuple[float, np.ndarray, np.ndarray, tuple[int, int], float, tuple[int, int]]:
    """Solve intrinsics from pre-detected multi-pattern views."""
    if len(views) < min_views:
        raise ValueError(f"Found {len(views)} valid views, need at least {min_views}")

    image_size = views[0][3]
    objpoints: list[np.ndarray] = []
    imgpoints: list[np.ndarray] = []
    pattern_counts: Counter[tuple[int, int]] = Counter()

    for path, pattern, corners, size in views:
        if size != image_size:
            raise ValueError(
                f"Inconsistent image resolution in {path}: {size} vs {image_size}"
            )
        objpoints.append(_make_object_points(pattern, square_size))
        imgpoints.append(np.asarray(corners, dtype=np.float32).reshape(-1, 1, 2))
        pattern_counts[pattern] += 1

    rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
        objpoints,
        imgpoints,
        image_size,
        None,
        None,
    )

    total_err = 0.0
    total_pts = 0
    for objp, imgp, rvec, tvec in zip(objpoints, imgpoints, rvecs, tvecs):
        projected, _ = cv2.projectPoints(objp, rvec, tvec, matrix, distortion)
        err = cv2.norm(
            imgp.reshape(-1, 2),
            projected.reshape(-1, 2),
            cv2.NORM_L2,
        )
        total_err += err * err
        total_pts += len(objp)

    mean_error = float(np.sqrt(total_err / max(1, total_pts)))
    primary_pattern = pattern_counts.most_common(1)[0][0]
    log.info(
        "Calibration complete: RMS=%.4f px, mean reprojection error=%.4f px (patterns=%s)",
        rms,
        mean_error,
        dict(pattern_counts),
    )
    return float(rms), matrix, distortion, image_size, mean_error, primary_pattern


def detect_from_image_paths(
    paths: Sequence[Path],
    patterns: Sequence[tuple[int, int]],
    detect_width: int = 800,
) -> list[tuple[Path, tuple[int, int], np.ndarray, tuple[int, int]]]:
    """Batch-detect multi-size checkerboards from saved image files."""
    clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
    ordered_patterns = list(patterns)
    views: list[tuple[Path, tuple[int, int], np.ndarray, tuple[int, int]]] = []

    for path in paths:
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None:
            log.warning("Skipping unreadable image: %s", path)
            continue
        h, w = img.shape[:2]
        pattern, corners = detect_checkerboard(
            img, ordered_patterns, clahe, detect_width=detect_width
        )
        if pattern is None or corners is None:
            log.warning("No checkerboard detected in %s", path.name)
            continue
        if ordered_patterns[0] != pattern:
            ordered_patterns.remove(pattern)
            ordered_patterns.insert(0, pattern)
        views.append((path, pattern, corners, (w, h)))

    return views


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--images",
        type=Path,
        help="calibrate from images in this directory instead of live capture",
    )
    parser.add_argument(
        "--capture-dir",
        type=Path,
        default=Path("calibration/front_camera/images"),
        help="directory for live-captured calibration images",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("calibration/front_camera/front_camera_calibration.npz"),
        help="output NumPy archive path",
    )
    parser.add_argument(
        "--patterns",
        type=str,
        default="7x6,7x7,8x6,8x7,8x8",
        help="comma-separated inner-corner patterns to detect (default: 7x6,7x7,8x6,8x7,8x8)",
    )
    parser.add_argument(
        "--columns",
        type=int,
        default=None,
        help="optional single inner-corner column count override",
    )
    parser.add_argument(
        "--rows",
        type=int,
        default=None,
        help="optional single inner-corner row count override",
    )
    parser.add_argument(
        "--square-size",
        type=float,
        default=25.0,
        help="physical checker square side in millimeters (default: 25)",
    )
    parser.add_argument(
        "--min-views",
        type=int,
        default=8,
        help="minimum valid checkerboard views (default: 8)",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=None,
        help="optional camera capture width override for high-res calibration (e.g. 1920)",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=None,
        help="optional camera capture height override for high-res calibration (e.g. 1080)",
    )
    parser.add_argument(
        "--detect-width",
        type=int,
        default=800,
        help="proxy width for fast corner search before full-res subpixel refinement (default: 800)",
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s: %(message)s",
    )
    if args.square_size <= 0:
        parser.error("--square-size must be greater than zero")
    if args.min_views < 3:
        parser.error("--min-views must be at least 3")

    try:
        if args.columns is not None or args.rows is not None:
            if args.columns is None or args.rows is None:
                parser.error("--columns and --rows must be provided together")
            if args.columns < 2 or args.rows < 2:
                parser.error("--columns and --rows must each be at least 2")
            patterns = [(args.columns, args.rows)]
        else:
            patterns = parse_patterns(args.patterns)
    except ValueError as exc:
        parser.error(str(exc))

    try:
        if args.images:
            paths = image_files(args.images)
            views = detect_from_image_paths(
                paths, patterns, detect_width=args.detect_width
            )
        else:
            camera_cfg = dict(load_config("cameras")["cameras"]["front"])
            if args.width is not None:
                camera_cfg["width"] = args.width
            if args.height is not None:
                camera_cfg["height"] = args.height
            if args.width is not None or args.height is not None:
                w_val = args.width or camera_cfg.get("width")
                h_val = args.height or camera_cfg.get("height")
                if w_val and h_val:
                    if "resolution" in camera_cfg:
                        camera_cfg["resolution"] = [w_val, h_val]
                    if "size" in camera_cfg:
                        camera_cfg["size"] = [w_val, h_val]

            camera = V4L2Camera("front", camera_cfg)
            camera.open()
            try:
                views = capture_views(
                    camera,
                    patterns,
                    args.capture_dir,
                    args.min_views,
                    camera_label="Front camera",
                    detect_width=args.detect_width,
                )
            finally:
                camera.close()
            if not views:
                log.info("Calibration cancelled")
                return 0

        rms, matrix, distortion, image_size, mean_error, primary_pattern = (
            calibrate_from_views(views, args.square_size, args.min_views)
        )
        output = args.output
        if not output.is_absolute():
            output = REPO_ROOT / output
        save_calibration(
            output,
            rms,
            matrix,
            distortion,
            image_size,
            mean_error,
            primary_pattern,
            args.square_size,
        )
    except (FileNotFoundError, OSError, RuntimeError, ValueError, KeyError) as exc:
        log.error("%s", exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())