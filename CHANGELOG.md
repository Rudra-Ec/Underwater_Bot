# Changelog

## [Unreleased] - 2026-12-01
### Added
- Phase 1: single-camera capture test with CPU pinning.
- `config/runtime.yaml`: CPU core plan (cpu0-5 A55, cpu6-7 A76), on/off switch.
- `config/cameras.yaml`: front/bottom by-path devices, 640x480 MJPG 30 fps, automatic exposure.
- `src/common/config.py`, `src/common/cpu_affinity.py`.
- `src/camera/camera_controls.py`, `src/camera/v4l2_capture.py`.
- `scripts/camera_setup.sh`, `tests/hardware/capture_test.py`.
