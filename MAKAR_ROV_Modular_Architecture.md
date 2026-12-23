# MAKAR Submarine / ROV
## Modular firmware architecture, sensor filtering, PID control, autotuning and dashboard specification

**Document status:** Architecture and implementation specification  
**Target controller:** ESP32-S3 (Arduino core 3.x)  
**Companion computer:** Radxa Linux board  
**Operator interface:** Existing Stage 2 Radxa HTML dashboard  
**Motor outputs:** Six ESCs / six BLDC thrusters  
**Sensors currently represented in firmware:** BNO055 IMU and MS5837 pressure/depth sensor  
**Important:** This document is a design specification, not a validated vehicle-control implementation. Complete the dry-bench, restrained-thruster and tethered-water validation stages before any free-water operation.

---

# 1. Project goals and design decisions

The firmware should be divided into independent modules with narrow interfaces. The ESP32-S3 owns all time-critical functions:

1. Read sensors.
2. Validate measurements and timestamps.
3. Filter valid measurements.
4. Estimate vehicle state.
5. Run independent control loops at fixed rates.
6. Mix controller outputs into six motor commands.
7. Enforce output limits, arming, watchdogs and emergency stop.
8. Publish telemetry and accept configuration commands.

The Radxa is a communications bridge and optional data logger. The browser is a supervisory interface. Neither should calculate motor outputs or close a control loop.

## 1.1 Existing hardware/software facts captured from the supplied project

| Item | Existing project value |
|---|---|
| MCU | ESP32-S3 |
| Arduino core | 3.x (`ledcAttach()` / `ledcWrite(pin, duty)`) |
| ESC outputs | M1 GPIO4, M2 GPIO5, M3 GPIO6, M4 GPIO7, M5 GPIO10, M6 GPIO11 |
| ESC update | 50 Hz, 14-bit LEDC in the supplied firmware |
| I²C SDA / SCL | GPIO8 / GPIO9 |
| I²C clock | 100 kHz |
| BNO055 | Address 0x28 in supplied firmware (0x29 if ADR is high) |
| Pressure sensor | BlueRobotics MS5837 library; model currently set to MS5837_30BA |
| IMU read interval | 50 ms (20 Hz) |
| Depth read interval | 200 ms (5 Hz); supplied code notes that the read can block for about 40 ms |
| Telemetry interval | 100 ms (10 Hz) |
| USB serial | 115200 baud |
| Laptop-to-Radxa path | Browser WebSocket to Radxa bridge |
| Nano-to-browser path | Web Serial at 115200 baud |
| Existing Nano controller frame | `C,leftX,rightY,up,down,hold,auto` |
| Existing ESP32 telemetry frame | `T,roll,pitch,yaw,ax,ay,az,depth,calSys,calGyro,calAccel,calMag` |
| Existing commands | `STOP`, `ZERO` |
| Existing stale-controller timeout | 350 ms |
| Existing initial arming delay | 5000 ms |

The supplied firmware currently treats M1–M4 as the four vertical motors and M5/M6 as left/right horizontal motors. It currently uses manual throttle/ramp logic, not closed-loop depth/attitude PID. `holdMode` and `autoMode` are reserved fields in the existing controller frame.

The supplied HTML dashboard currently displays controller readings, BNO055/MS5837 telemetry, camera feeds, connection state and STOP/depth-zero actions. It does not yet implement PID configuration or autotuning fields. The protocol and dashboard sections below define those additions.

## 1.2 Clarify the physical thrust convention before coding the mixer

A propeller that accelerates water downward experiences an upward reaction force. Therefore, “motor thrusting downward to make the submarine sink” is ambiguous: it may describe the direction of the water jet, the motor axis, or the desired vehicle motion.

For every thruster, record:
- physical location (front-left, front-right, rear-left, rear-right, left horizontal, right horizontal);
- propeller/duct orientation;
- positive ESC command direction;
- measured direction of vehicle force;
- whether the ESC/propeller can reverse thrust.

Do not assume that M1–M4 are all mounted with the same sign. The motor mixer must use a configurable sign for each motor, verified with propellers removed where possible and then with a safe restrained thrust test. The four vertical motors can produce common heave plus roll/pitch moments only if their positions and orientations provide the required leverage. Two horizontal motors can provide common forward/reverse force and differential yaw; they cannot independently provide arbitrary lateral translation.

---

# 2. Sensor libraries and filtering

## 2.1 Do the existing libraries filter sensor readings?

Not in the way this application needs.

- `Adafruit_BNO055` provides sensor communication, sensor fusion outputs and calibration status. Its internal fusion is useful, but it is not a replacement for application-level spike rejection, stale-data checks, plausibility checks or control-loop filtering.
- The BlueRobotics `MS5837` library handles sensor communication and converts pressure/temperature readings into quantities such as depth. Do not assume its returned depth is filtered for your vehicle dynamics.
- `Wire` provides I²C communication. It does not filter measurements.
- A PID library, if used, calculates controller output; it does not automatically clean sensor data.

The BNO055 and MS5837 are **digital I²C sensors**, not analog sensors whose analog voltages are transported over I²C. The ESP32 reads digital registers/data and the sensor library returns numeric values. If a separate fuel-gauge or analog pressure transducer is added, its interface must be identified separately: an ADC-connected analog sensor is not an I²C sensor unless it is behind an ADC/I²C converter.

## 2.2 Recommended filter pipeline

Use this pipeline for each measurement:

`raw read -> read/transport status -> range/plausibility validation -> spike rejection -> low-pass filter -> calibrated engineering value -> state estimator / PID`

Keep raw and filtered values separately. Record sample timestamp, validity and age. Never convert an invalid reading into zero; use an explicit validity flag and retain `NAN` or a safe invalid state for diagnostics.

### Recommended starting choices

| Signal | First-stage treatment | Control use |
|---|---|---|
| BNO055 roll/pitch | Validate range and finite value; light EMA or low-pass | Attitude loops |
| BNO055 yaw/heading | Wrap-aware angle filtering; do not average 359° and 1° to 180° | Yaw loop |
| BNO055 acceleration | Range check; light low-pass; use only with a clear estimator purpose | Diagnostics / future estimator |
| MS5837 pressure/depth | Validate sensor status and plausible rate; median-of-3 or spike rejection, then light EMA | Depth loop |
| Fuel gauge (if fitted) | Validate ADC/I²C reading, calibrate units, median/EMA | Telemetry and low-voltage safety |
| Analog pressure sensor (if fitted) | ADC calibration, median/EMA, range/rate checks | Only after sensor model and scaling are known |

Do not stack multiple slow filters without measuring the resulting delay. A filter that looks smooth on the dashboard can make a vehicle unstable by delaying feedback. Tune filter cutoff/sample rate from logged data and the measured vehicle response.

## 2.3 Small filter module: implement locally or use a library?

For a safety-critical controller, keep a small, deterministic filter interface in your own `filters/` module. This avoids tying control behavior to a third-party API and makes timing, initialization and validity rules explicit.

Possible external libraries include:
- **AlashFilter**: offers EMA, moving average, median, Kalman and One Euro style filters, and advertises ESP32 compatibility. Review its source, license, memory behavior and timing before adopting it.
- **MedianFilter**: offers a heap-free median implementation. Verify ESP32 compatibility and test worst-case execution time.
- A custom fixed-size median-of-3 and EMA implementation is also simple and avoids dynamic allocation.

Do not install a filter library just because it exists. Pick one implementation, benchmark it on the actual ESP32-S3, and document the filter parameters. A lightweight custom EMA plus median-of-3 is a reasonable first implementation.

### EMA definition

For a scalar measurement:

`filtered[k] = alpha * raw[k] + (1 - alpha) * filtered[k-1]`

Compute alpha from measured `dt` and a configured time constant:

`alpha = dt / (tau + dt)`

This is preferable to a hard-coded alpha when sample intervals vary. Reject non-finite values and reinitialize the filter after a sensor recovery rather than blending a newly recovered reading with stale state.

### Yaw/heading wrap handling

Do not apply a normal scalar EMA directly to degrees around the 0/360 boundary. Compute the shortest signed angular difference:

`delta = wrapTo180(rawYaw - filteredYaw)`

`filteredYaw = wrapTo360(filteredYaw + alpha * delta)`

For a full attitude estimator, consider quaternions rather than independently filtering Euler angles. The BNO055 already provides fused orientation; avoid fusing the same measurements a second time without a deliberate estimator design.

---

# 3. Proposed repository / folder structure

Use one Arduino/PlatformIO project with `.h` interfaces and `.cpp` implementations. Keep `main.cpp` small.

```text
makar-rov/
├── README.md
├── platformio.ini
├── partitions.csv
├── include/
│   ├── AppConfig.h
│   ├── BoardPins.h
│   ├── BuildInfo.h
│   ├── Protocol.h
│   ├── SafetyLimits.h
│   └── Version.h
├── src/
│   ├── main.cpp
│   ├── app/
│   │   ├── App.h
│   │   └── App.cpp
│   ├── sensors/
│   │   ├── ISensor.h
│   │   ├── SensorManager.h
│   │   ├── SensorManager.cpp
│   │   ├── Bno055Sensor.h
│   │   ├── Bno055Sensor.cpp
│   │   ├── Ms5837Sensor.h
│   │   ├── Ms5837Sensor.cpp
│   │   ├── FuelGaugeSensor.h
│   │   ├── FuelGaugeSensor.cpp
│   │   ├── AnalogPressureSensor.h
│   │   └── AnalogPressureSensor.cpp
│   ├── filters/
│   │   ├── IFilter.h
│   │   ├── EmaFilter.h
│   │   ├── EmaFilter.cpp
│   │   ├── Median3Filter.h
│   │   ├── Median3Filter.cpp
│   │   ├── AngleFilter.h
│   │   ├── AngleFilter.cpp
│   │   ├── FilterBank.h
│   │   └── FilterBank.cpp
│   ├── estimation/
│   │   ├── VehicleState.h
│   │   ├── StateEstimator.h
│   │   └── StateEstimator.cpp
│   ├── control/
│   │   ├── PidController.h
│   │   ├── PidController.cpp
│   │   ├── ControlManager.h
│   │   ├── ControlManager.cpp
│   │   ├── SetpointManager.h
│   │   ├── SetpointManager.cpp
│   │   ├── MotorMixer.h
│   │   ├── MotorMixer.cpp
│   │   ├── ControlAllocation.h
│   │   └── ControlAllocation.cpp
│   ├── autotune/
│   │   ├── AutoTune.h
│   │   ├── AutoTune.cpp
│   │   ├── RelayTest.h
│   │   ├── RelayTest.cpp
│   │   ├── ZieglerNichols.h
│   │   └── ZieglerNichols.cpp
│   ├── actuators/
│   │   ├── EscDriver.h
│   │   ├── EscDriver.cpp
│   │   ├── MotorManager.h
│   │   └── MotorManager.cpp
│   ├── comms/
│   │   ├── SerialProtocol.h
│   │   ├── SerialProtocol.cpp
│   │   ├── TelemetryPublisher.h
│   │   ├── TelemetryPublisher.cpp
│   │   ├── CommandHandler.h
│   │   └── CommandHandler.cpp
│   ├── config/
│   │   ├── ConfigStore.h
│   │   ├── ConfigStore.cpp
│   │   ├── PidConfig.h
│   │   └── PidConfig.cpp
│   ├── safety/
│   │   ├── SafetyManager.h
│   │   ├── SafetyManager.cpp
│   │   ├── Watchdog.h
│   │   └── Watchdog.cpp
│   └── utils/
│       ├── Units.h
│       ├── MathUtils.h
│       ├── MathUtils.cpp
│       ├── Timebase.h
│       └── RingBuffer.h
├── test/
│   ├── test_filters/
│   ├── test_pid/
│   ├── test_motor_mixer/
│   ├── test_protocol/
│   └── test_autotune_math/
├── radxa/
│   ├── bridge/
│   │   ├── bridge.py
│   │   └── protocol.py
│   ├── systemd/
│   │   └── makar-bridge.service
│   └── README.md
├── dashboard/
│   ├── index.html
│   ├── css/
│   │   └── dashboard.css
│   └── js/
│       ├── app.js
│       ├── serial.js
│       ├── websocket.js
│       ├── telemetry.js
│       ├── pid-panel.js
│       └── autotune-panel.js
└── docs/
    ├── architecture.md
    ├── wiring-and-thruster-map.md
    ├── sensor-calibration.md
    ├── control-loops.md
    ├── pid-autotune.md
    ├── serial-protocol.md
    ├── dashboard.md
    └── test-and-safety-plan.md
```

If Arduino IDE is used instead of PlatformIO, keep the same module boundaries but ensure each `.cpp` is in a location compiled by the IDE. PlatformIO is recommended for this multi-file project because dependencies, tests and build configuration are easier to manage.

---

# 4. Module responsibilities and public interfaces

## 4.1 `BoardPins.h`

Only hardware pin assignments belong here.

```cpp
#pragma once
#include <stdint.h>

namespace BoardPins {
constexpr uint8_t I2C_SDA = 8;
constexpr uint8_t I2C_SCL = 9;
constexpr uint8_t MOTOR_COUNT = 6;
constexpr uint8_t ESC[MOTOR_COUNT] = {4, 5, 6, 7, 10, 11};
}
```

Do not scatter GPIO numbers across drivers.

## 4.2 `VehicleState.h`

One snapshot of the vehicle state. Include timestamps and validity flags.

```cpp
#pragma once
#include <stdint.h>

struct VehicleState {
  uint32_t timestampMs = 0;
  bool imuValid = false;
  bool depthValid = false;

  float rollDeg = 0.0f;
  float pitchDeg = 0.0f;
  float yawDeg = 0.0f;
  float depthM = 0.0f;

  float axMps2 = 0.0f;
  float ayMps2 = 0.0f;
  float azMps2 = 0.0f;

  uint8_t calSys = 0;
  uint8_t calGyro = 0;
  uint8_t calAccel = 0;
  uint8_t calMag = 0;

  uint32_t imuAgeMs = UINT32_MAX;
  uint32_t depthAgeMs = UINT32_MAX;
};
```

Use project-wide units: degrees, metres, metres/second², seconds and normalized controller outputs. Never mix centimetres and metres in a PID loop.

## 4.3 `ISensor.h`

```cpp
#pragma once
#include <stdint.h>

class ISensor {
public:
  virtual ~ISensor() = default;
  virtual bool begin() = 0;
  virtual bool update(uint32_t nowMs) = 0;
  virtual bool isHealthy(uint32_t nowMs) const = 0;
};
```

`Bno055Sensor` and `Ms5837Sensor` own their hardware library objects and raw measurement snapshots. They should not know about PID.

## 4.4 `SensorManager.h/.cpp`

Responsibilities:
- initialize I²C once;
- initialize each sensor and report which devices were found;
- schedule each sensor at its own rate;
- retain raw measurements and timestamps;
- report health and age;
- avoid long blocking work in the control tick.

The supplied MS5837 read can block for roughly 40 ms. Do not allow this to block a 50 Hz or faster control loop. Measure the actual duration. If the library read is blocking, schedule it carefully or refactor/use a non-blocking conversion/read sequence if the sensor/library supports it. The control scheduler must detect missed deadlines.

## 4.5 `FilterBank.h/.cpp`

Owns one filter instance per signal. Expose:
- `reset()`;
- `update(raw, dtSeconds, valid)`;
- `value()`;
- `isValid()`;
- `ageMs()`.

Use fixed-size buffers; avoid dynamic allocation in the control loop.

## 4.6 `PidController.h/.cpp`

Implement a project-owned PID with:
- fixed `dt` supplied by the scheduler;
- proportional, integral and derivative terms;
- derivative on measurement to reduce setpoint kick;
- derivative low-pass filter;
- output saturation;
- conditional integration or back-calculation anti-windup;
- integrator reset/bumpless transfer;
- gain validation;
- telemetry getters for P, I, D, error, output and saturation.

Suggested interface:

```cpp
struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
};

struct PidTelemetry {
  float setpoint = 0.0f;
  float measurement = 0.0f;
  float error = 0.0f;
  float pTerm = 0.0f;
  float iTerm = 0.0f;
  float dTerm = 0.0f;
  float output = 0.0f;
  bool saturated = false;
};

class PidController {
public:
  void configure(const PidGains& gains, float outMin, float outMax);
  float update(float setpoint, float measurement, float dtSeconds);
  void reset(float currentMeasurement);
  const PidTelemetry& telemetry() const;
};
```

Do not use one global PID instance for multiple axes. Every loop needs independent gains and state.

## 4.7 `MotorMixer.h/.cpp`

Converts normalized control requests into six bounded motor demands. It must be the only module that knows the physical allocation matrix and motor sign/scale configuration.

Input: heave, roll, pitch, forward and yaw requests.  
Output: six normalized motor demands in `[-1,+1]` internally, then ESC-specific commands after direction and range checks.

For one-direction ESCs, do not pretend negative output is available. A negative command must be handled according to the actual ESC/propeller capability: clamp to neutral or use a verified reversible ESC protocol. Do not silently map negative to a positive pulse.

---

# 5. Control architecture and loop definitions

## 5.1 Independent control loops

Use these logical loops:

| Loop | Sensor feedback | Setpoint | Output |
|---|---|---|---|
| Depth / heave | MS5837 depth (m) | target depth (m) | common vertical thrust |
| Roll | BNO055 roll (deg) | target roll (deg), normally 0 | differential vertical thrust |
| Pitch | BNO055 pitch (deg) | target pitch (deg), normally 0 | differential vertical thrust |
| Yaw / heading | BNO055 heading (deg) | target heading (deg) | differential horizontal thrust |
| Forward / surge | Operator command (later velocity sensor if fitted) | requested forward effort/speed | common horizontal thrust |

The forward path is open-loop effort unless a suitable velocity sensor is installed. Do not label a joystick throttle mapping as a speed PID.

The four vertical thrusters are allocated the combined heave, roll and pitch requests. The two horizontal thrusters are allocated common forward and differential yaw requests. This allocation must be derived from actual thruster geometry, not assumed from motor numbering.

## 5.2 Loop rates

Initial software scheduling targets (to be validated with timing measurements):

| Task | Initial target |
|---|---:|
| ESC output refresh | 50 Hz if required by the ESC protocol |
| Main control calculation | 50 Hz (20 ms) initially |
| BNO055 acquisition | 20 Hz as in existing code |
| MS5837 acquisition | 5 Hz as in existing code, subject to blocking-time review |
| Telemetry publish | 10 Hz as in existing code |
| Dashboard PID/config updates | event-driven, not part of the real-time loop |
| Safety checks | every main loop iteration |

A 50 Hz controller cannot obtain new depth information at 50 Hz if the pressure sensor only updates at 5 Hz. The depth controller should use the latest valid depth with its age exposed; it must not invent new samples. Tune depth control with the actual sensor update latency in mind.

Use `micros()`/monotonic time for control `dt`, enforce a maximum allowed `dt`, and skip/reset safely after a deadline overrun. Do not run PID using an assumed constant time if the actual loop timing varies significantly.

## 5.3 Setpoint and control mode behavior

Modes:
- `MANUAL`: direct operator thrust requests, with hard output limits and safety supervision.
- `DEPTH_HOLD`: depth PID controls common vertical thrust.
- `ATTITUDE_HOLD`: roll and pitch PIDs stabilize the vehicle.
- `HEADING_HOLD`: yaw PID controls differential horizontal thrust.
- `STABILIZE`: attitude and heading loops active while operator controls desired heave/forward.
- `AUTONOMOUS`: reserved until navigation, command validation and independent failsafes are implemented.

Do not enable a mode solely because the dashboard checkbox is selected. The ESP32 must validate that the required sensors are healthy, the vehicle is armed, setpoints are within configured bounds and the mode transition is permitted.

On mode transitions:
- initialize controller state bumplessly;
- reset or track integrators as appropriate;
- ramp setpoints and output changes;
- reject transitions if required sensors are stale or invalid.

## 5.4 Depth sign convention

Choose one convention and use it everywhere:
- depth is positive downward from the surface;
- depth setpoint is in metres;
- positive depth error means the vehicle is shallower than requested.

Then experimentally establish whether positive heave PID output should increase or decrease each vertical ESC command. The physical thruster force direction determines this sign. Do not infer it from the word “down”.

## 5.5 Mixer equations (logical starting point only)

Let:
- `H` = heave request;
- `R` = roll correction;
- `P` = pitch correction;
- `F` = forward request;
- `Y` = yaw correction.

A conceptual four-corner vertical mixer is:

```text
M1 = H + s1*R + t1*P
M2 = H + s2*R + t2*P
M3 = H + s3*R + t3*P
M4 = H + s4*R + t4*P
```

where each `s` and `t` is determined by motor position, axis, thrust direction and sign. For a rectangular layout, the roll signs generally differ between left/right sides and pitch signs differ between front/rear rows, but the actual mapping must be confirmed against the installed vehicle.

Horizontal mixer:

```text
M5 = F + Y
M6 = F - Y
```

This matches the conceptual common-mode/differential arrangement already present in the supplied firmware, but the actual signs must be tested. Apply desaturation: when one motor exceeds its limit, scale the combined vector while preserving the relative control mix as much as possible. Do not independently clamp each motor if that destroys attitude authority.

**Important:** The equations above are allocation templates, not final motor pin instructions. Fill in the thruster geometry table in `docs/wiring-and-thruster-map.md` before enabling closed-loop control.

---

# 6. Main loop execution order

`main.cpp` should only initialize and call the application scheduler.

Recommended sequence:

```text
setup()
  initialize serial protocol
  initialize safe ESC outputs (neutral/minimum)
  initialize sensors
  load and validate saved configuration
  initialize filters and PID controllers
  initialize watchdog / safety state
  wait for deliberate arming sequence

loop()
  read and parse incoming commands
  update sensor acquisition when due
  validate sensor freshness and plausibility
  update filters
  update vehicle state estimate
  run safety manager
  if control tick due:
      update setpoint manager
      run enabled PID controllers
      run motor mixer
      apply slew limits and ESC limits
      write ESC outputs
  publish telemetry when due
  persist configuration only on explicit save command
```

Never put flash writes, JSON parsing, long serial operations or dashboard communication in the PID update path.

---

# 7. PID implementation and stored values

## 7.1 Store independent PID configurations

Create one persistent record per loop:

```cpp
enum class LoopId : uint8_t {
  DEPTH = 0,
  ROLL,
  PITCH,
  YAW,
  LOOP_COUNT
};

struct PidConfig {
  float kp;
  float ki;
  float kd;
  float outputMin;
  float outputMax;
  float integralMin;
  float integralMax;
  float derivativeTau;
  float setpointMin;
  float setpointMax;
  bool enabled;
};

struct PidConfigSet {
  uint16_t schemaVersion;
  PidConfig loops[static_cast<uint8_t>(LoopId::LOOP_COUNT)];
  uint32_t crc32;
};
```

Also store:
- configuration schema version;
- last-known-good configuration;
- calibration metadata and date;
- control-loop sample period;
- sensor filter parameters;
- thruster signs and mixer coefficients;
- ESC neutral/min/max values;
- configuration CRC.

Do not store live integrator state as a value to restore after reboot. Initialize integrators safely at startup. Persist gains and configuration, not transient controller state.

## 7.2 Persistence

Use ESP32 Preferences/NVS (or another wear-levelled configuration store) for small configuration records. Validate every loaded value:
- finite numeric values only;
- gains non-negative and below project-defined maximums;
- min less than max;
- setpoint limits within physical test envelope;
- valid schema and CRC.

Use two-slot/last-known-good update logic: write a new validated record, verify it, then mark it active. A failed or partial save must not corrupt the previous working configuration.

Dashboard edits should be staged in RAM. Require an explicit **Apply** command to apply them and an explicit **Save to ESP32** command to persist them. Include **Restore defaults** and **Load saved values**. Never save every slider movement to flash.

---

# 8. Autotuning: Klipper method, Ziegler–Nichols and the requested five-by-five test

## 8.1 What Klipper actually does

Klipper's `PID_CALIBRATE` is a heater autotune. Its implementation:
1. switches heater output between maximum and zero around a target with a small target offset;
2. records temperature peaks and their times;
3. estimates ultimate gain `Ku` and oscillation period `Tu` using the Åström–Hägglund relay-feedback approach;
4. applies Ziegler–Nichols PID relationships to calculate gains;
5. reports the resulting gains for explicit saving.

It is **not** a generic routine that simply tests five arbitrary setpoints five times. The supplied request for “5 setpoints, 5 iterations” should therefore be treated as a MAKAR-specific extension, not as a literal description of Klipper's source algorithm.

Klipper's heater process is slow and relatively constrained. A submarine is a coupled, nonlinear, delayed system with thrust saturation, buoyancy, tether forces, changing payload and potentially dangerous motion. Do not copy Klipper's heater autotune control action directly onto submerged thrusters.

## 8.2 Safe MAKAR adaptation

Implement a supervised relay-feedback identification test separately for each axis, only in a controlled test fixture or restrained test tank with a physical safety operator and independent kill mechanism.

Requested five-by-five structure:
- **Five excitation levels:** five small, pre-approved relay amplitudes around the neutral operating point, increasing only within a conservative test envelope.
- **Five accepted oscillation cycles per level:** record peak/trough amplitude and period for each cycle.
- This is a data-collection schedule; it does not mean the vehicle should be commanded through five depth targets or five large motions.
- Each test level must be separately approved and must abort on excessive attitude/depth excursion, sensor fault, output saturation, timeout, unexpected thrust, or operator STOP.
- Start with one axis at a time. Disable other automatic loops during that axis test, except independent safety stabilization/limits that are explicitly part of the test plan.

For depth autotune, use a safe shallow tank test with a physical tether/handling system and very small vertical excitation. For roll/pitch/yaw, use a fixture or controlled test environment. Do not run an unattended autotune in open water.

## 8.3 Relay test data and equations

For a relay output amplitude `d` and measured steady oscillation amplitude `a` (same normalized output/measurement convention used by the identification procedure), the ideal relay estimate is:

`Ku = 4*d / (pi*a)`

Estimate `Tu` as the robust average/median of accepted peak-to-peak periods. Reject cycles that are clipped, irregular, contaminated by a safety intervention, or not sufficiently periodic.

For classic Ziegler–Nichols closed-loop PID in parallel form:

```text
Kp = 0.6 * Ku
Ki = 1.2 * Ku / Tu
Kd = 0.075 * Ku * Tu
```

These values can be aggressive. Treat them as candidate starting values, not approved operating gains. Apply conservative scaling, for example a configurable fraction of the calculated gains, and validate with manual step-response tests. The selected scaling factor must be recorded with the tuning result.

If using the exact Klipper-style intermediate form:
`Ti = 0.5*Tu`, `Td = 0.125*Tu`, `Kp = 0.6*Ku`, then `Ki = Kp/Ti`, `Kd = Kp*Td`.

Use consistent units. If output is normalized thrust and measurement is metres, then gains have corresponding units. A `Tu` in seconds must be used with gains configured for seconds.

## 8.4 Five-level / five-cycle data acceptance

For each level, store:
- axis ID;
- relay amplitude;
- start/end time;
- sensor sample rate and age;
- five cycle periods;
- five peak/trough amplitudes;
- calculated `Ku`, `Tu`, `Kp`, `Ki`, `Kd`;
- saturation percentage;
- rejected-cycle count and rejection reason;
- safety events;
- operator approval and test environment metadata.

Require a minimum number of valid cycles at each level. If a level does not produce clean, repeatable oscillations, mark it **inconclusive** rather than extrapolating. Compare estimates across the five excitation levels. Large disagreement indicates nonlinearity, saturation, excessive noise or poor test conditions; do not automatically apply gains.

## 8.5 Autotune state machine

```text
IDLE
  -> PRECHECK
  -> OPERATOR_CONFIRM
  -> AXIS_ISOLATION
  -> LEVEL_1 ... LEVEL_5
       -> APPLY_SMALL_RELAY
       -> RECORD_PEAKS
       -> VALIDATE_5_CYCLES
       -> CHECK_SAFETY
  -> CALCULATE_CANDIDATE_GAINS
  -> REVIEW_REQUIRED
  -> APPLY_CANDIDATE (operator action)
  -> VALIDATION_TEST
  -> COMPLETE
```

Any safety fault transitions to `ABORTED`, commands safe motor output, disables the autotune and records why it stopped. No automatic transition from `COMPLETE` to active vehicle control.

## 8.6 Autotune dashboard controls

For each loop:
- Start autotune (disabled unless prechecks pass);
- selected axis;
- test level 1–5;
- cycle 1–5;
- relay amplitude;
- live peak/trough;
- estimated `Ku` and `Tu`;
- candidate gains;
- confidence/consistency status;
- abort reason;
- **Review candidate**;
- **Apply candidate**;
- **Save gains**.

Show a persistent banner that autotuning is an attended test operation. Browser disconnection must abort or safely terminate the test on the ESP32; the MCU must not rely on the browser to stop it.

---

# 9. Dashboard: PID fields for every control loop

Add a new **PID CONTROL** panel to the existing monochrome dashboard. The existing dashboard's WebSocket connection and `sendToEsp()` path can be extended, but the ESP32 remains authoritative.

Create one card per loop:
- DEPTH
- ROLL
- PITCH
- YAW

Each card should show:

| Field | Meaning |
|---|---|
| Enabled | Loop enable state |
| Setpoint | Target in metres or degrees |
| Process value | Current filtered measurement |
| Error | Setpoint minus process value (wrap-aware for yaw) |
| Kp | Proportional gain |
| Ki | Integral gain |
| Kd | Derivative gain |
| P term | Current proportional contribution |
| I term | Current integral contribution |
| D term | Current derivative contribution |
| Output | Controller output |
| Output limits | Minimum/maximum |
| Saturation | Whether output is limited |
| Sample time | Actual loop update period |
| Sensor age | Age of latest valid sample |
| Mode | Manual / hold / tuning / fault |

Buttons:
- **Read from controller**
- **Apply values**
- **Save to ESP32**
- **Load saved**
- **Restore defaults**
- **Reset integrator** (only while safe and allowed)
- **Start autotune**
- **Abort autotune**

Use numeric input validation and show units next to every field. Display the gains currently active on the ESP32, not just values currently typed into the browser.

## 9.1 Dashboard interaction rules

- Do not send a PID command on every keystroke.
- Validate all fields in the browser for convenience, then validate them again on the ESP32.
- Apply a complete atomic configuration for one loop; do not partially update `Kp` while leaving a malformed `Ki` or `Kd`.
- Include a monotonically increasing config revision.
- Show pending, applied, saved, rejected and disconnected states.
- If the browser disconnects, the ESP32 retains its last valid configuration but must follow the configured communications failsafe policy for vehicle operation.
- The dashboard is not a safety-rated emergency stop. Provide an independent physical power/kill path.

---

# 10. Serial/WebSocket protocol additions

Keep existing commands working during migration:
- `C,...` controller input frame;
- `T,...` legacy telemetry;
- `STOP`;
- `ZERO`.

However, comma-separated unversioned frames are brittle as the protocol grows. Add a versioned, line-delimited JSON protocol or a compact framed protocol with CRC. JSON is easier to inspect during development; keep parsing outside the control tick.

Suggested messages (illustrative schema):

### Read current PID configuration

```json
{"v":1,"type":"pid_get","request_id":12}
```

### Apply one loop's gains

```json
{
  "v":1,
  "type":"pid_set",
  "request_id":13,
  "loop":"depth",
  "revision":4,
  "kp":0.8,
  "ki":0.05,
  "kd":0.12,
  "output_min":-0.25,
  "output_max":0.25
}
```

### Save validated configuration

```json
{"v":1,"type":"config_save","request_id":14}
```

### Set a hold setpoint

```json
{"v":1,"type":"setpoint","request_id":15,"loop":"depth","value":0.5,"unit":"m"}
```

### Start / abort autotune

```json
{"v":1,"type":"autotune_start","request_id":16,"loop":"depth","profile":"five_level_five_cycle"}
{"v":1,"type":"autotune_abort","request_id":17}
```

### PID telemetry

```json
{
  "v":1,
  "type":"pid_telemetry",
  "loop":"depth",
  "setpoint":0.50,
  "measurement":0.47,
  "error":0.03,
  "p":0.02,
  "i":0.01,
  "d":-0.002,
  "output":0.028,
  "saturated":false,
  "sample_dt_ms":20,
  "sensor_age_ms":35
}
```

### Acknowledgement

```json
{"v":1,"type":"ack","request_id":13,"ok":true,"revision":4,"message":"Applied"}
```

Every command must have:
- protocol version;
- bounded line/frame size;
- request ID;
- strict field validation;
- command authorization/state checks;
- acknowledgement or error;
- timeout and replay/duplicate handling where appropriate.

A command to apply or save PID settings must never directly command a motor. Motor commands are generated only by the control manager after all safety checks.

---

# 11. Safety manager and failsafe behavior

A software STOP message is not a substitute for a hardware kill switch. Design an independent means of removing actuator power, suitable for the actual ESC/battery system.

At minimum, implement:
- boot-time neutral outputs and deliberate arming;
- physical emergency stop / power isolation;
- controller-frame timeout;
- Radxa/browser communication timeout policy;
- sensor stale-data timeout;
- invalid/non-finite sensor detection;
- pressure/depth range and rate plausibility limits;
- IMU calibration/health monitoring;
- ESC output min/max and slew limits;
- battery undervoltage monitoring if a suitable sensor is installed;
- watchdog and control-loop deadline monitoring;
- autotune abort limits;
- safe mode transitions;
- fault/event log with timestamp and reason.

The current firmware has a 5-second startup wait, a 350 ms controller-frame timeout and a latched software emergency stop. Preserve and improve these protections, but do not assume that the browser's 350 ms timeout or the ESP32's current timeout is sufficient for every failure. Define exactly what happens when each link or sensor fails.

For a depth-hold failure, do not continue integrating against a stale pressure reading. Disable depth PID and transition to a prevalidated safe behavior. The correct safe behavior (neutral thrust, controlled ascent, or another response) depends on buoyancy, thruster orientation, vehicle mass and mission hazard analysis; it cannot be chosen from the supplied images/code alone.

**Propeller safety:** all initial tests must be performed with propellers removed or in a properly guarded/contained test setup. Secure the vehicle and keep people clear of all rotating components. Water testing requires a tether/handling plan and an independent kill path.

---

# 12. Configuration defaults and calibration

Do not invent final PID gains. Start with conservative gains of zero (controller disabled) or explicitly documented bench-only values. Enable a loop only after:
1. sensor units and signs are verified;
2. actuator mapping is verified;
3. output limits are set;
4. a manual response test is logged;
5. a candidate gain set is reviewed;
6. the loop is tested at low authority in a controlled environment.

Calibrate:
- BNO055 mounting orientation and axis mapping;
- BNO055 calibration status;
- MS5837 model (02BA or 30BA must match the actual sensor);
- fluid density (fresh water vs seawater);
- depth zero procedure at known surface pressure;
- pressure sensor depth conversion and sign;
- each thruster's physical direction and output curve;
- ESC neutral/min/max and arming behavior;
- motor-to-vehicle-axis allocation signs.

The supplied code currently uses `MS5837_30BA` and fluid density `997`; these are configuration assumptions, not confirmed hardware facts. Verify the exact sensor variant and operating water before relying on depth readings.

---

# 13. Build/dependency plan

Keep third-party libraries limited and pinned to tested versions. Existing dependencies:
- Arduino ESP32 core 3.x;
- `Wire`;
- Adafruit Unified Sensor;
- Adafruit BNO055;
- BlueRobotics MS5837 library.

Potential optional dependencies:
- a reviewed median/EMA filter library, or the project's own fixed-memory filters;
- ArduinoJson (if JSON protocol is selected);
- no PID library is mandatory if the project implements and unit-tests its own fixed-dt PID.

A common Arduino PID library can provide sample-time handling, output limits and basic anti-windup behavior, but check its derivative convention, time scaling, direction, integral behavior and license before adopting it. Do not assume a library's default sample time matches this project's loop. A project-owned PID module is preferable when the dashboard needs detailed P/I/D telemetry and deterministic behavior.

For PlatformIO, pin dependency versions in `platformio.ini` after verifying them on the target board. Do not automatically float to latest versions for a vehicle controller.

---

# 14. Implementation milestones

## Milestone 1 — Refactor without changing behavior
- Move pin definitions and constants into headers.
- Move BNO055/MS5837 into sensor classes.
- Move ESC writes into `EscDriver`.
- Preserve existing manual behavior and serial protocol.
- Verify all six ESC outputs remain at neutral on boot and STOP.

## Milestone 2 — Sensor quality
- Add timestamps, validity and age.
- Add median-of-3 and EMA filters.
- Add yaw wrap handling.
- Log raw and filtered values.
- Measure sensor read blocking time and control-loop jitter.

## Milestone 3 — Control framework, motors disabled
- Add fixed-rate scheduler.
- Add PID module and unit tests.
- Add setpoint manager and output limits.
- Add motor mixer unit tests using known motor geometry.
- Run software-in-the-loop tests before enabling ESC outputs.

## Milestone 4 — Dashboard configuration
- Add PID cards for depth, roll, pitch and yaw.
- Add protocol request/acknowledgement handling.
- Add staged apply/save/load workflow.
- Verify dashboard cannot bypass ESP32 safety checks.

## Milestone 5 — Single-loop manual tuning
- Validate one axis at a time.
- Begin with low authority and conservative gains.
- Record step responses and saturation.
- Verify stability after sensor/filter changes.

## Milestone 6 — Supervised autotune
- Implement relay identification state machine.
- Add five excitation levels and five accepted cycles per level.
- Require operator confirmation and safety prechecks.
- Generate candidate Ziegler–Nichols gains only.
- Require explicit review/apply/save and validation.

## Milestone 7 — Integrated tank testing
- Test depth, roll, pitch and yaw separately.
- Test coupled loops at low authority.
- Test communication loss, sensor unplug, watchdog, STOP and power isolation.
- Test with the intended payload, tether and water conditions.
- Keep a signed test record for every gain set and firmware revision.

---

# 15. Required unit and integration tests

| Test | Expected result |
|---|---|
| EMA step input | Output converges with documented time constant |
| Median-of-3 spike | Single-sample spike rejected |
| Yaw 359° to 1° | Filter moves through 0°, not 180° |
| NaN sensor sample | Rejected; validity becomes false |
| Stale depth | Depth loop is inhibited per safety policy |
| PID zero gains | Output remains zero except explicitly designed feed-forward |
| PID saturation | Output stays within bounds; integrator does not wind up |
| PID variable dt | Correct time scaling or safe rejection of invalid dt |
| Yaw error wrap | Shortest angular error is used |
| Mixer signs | Each motor's effect matches the measured geometry table |
| Mixer saturation | Output remains bounded and preserves control priority |
| Invalid config | Rejected without overwriting last-known-good config |
| CRC mismatch | Config rejected |
| Duplicate request ID | No duplicate save/action |
| Browser disconnect | ESP32 follows local failsafe policy |
| Nano/controller timeout | Motor outputs transition to configured safe state |
| STOP during autotune | Autotune aborts and motor output becomes safe |
| Sensor unplug during hold | Affected loop disables/aborts safely |
| Flash save interruption | Last-known-good config remains recoverable |

---

# 16. Dashboard field-to-controller mapping

| Dashboard field | Protocol/controller field |
|---|---|
| Depth Kp/Ki/Kd | `pid_set`, loop `depth` |
| Roll Kp/Ki/Kd | `pid_set`, loop `roll` |
| Pitch Kp/Ki/Kd | `pid_set`, loop `pitch` |
| Yaw Kp/Ki/Kd | `pid_set`, loop `yaw` |
| Setpoint | `setpoint` |
| P/I/D contributions | `pid_telemetry.p/i/d` |
| Controller output | `pid_telemetry.output` |
| Sensor age | `pid_telemetry.sensor_age_ms` |
| Sample period | `pid_telemetry.sample_dt_ms` |
| Saturation indicator | `pid_telemetry.saturated` |
| Apply | `pid_set` / apply command |
| Save | `config_save` |
| Load | `pid_get` / config response |
| Autotune progress | `autotune_status` |
| Candidate gains | `autotune_result` |
| Abort | `autotune_abort` |

Keep the existing monochrome dashboard design language. Add the PID section without changing the established camera, controller-input, vehicle-telemetry and connection panels.

---

# 17. References and source notes

The following references support library and algorithm decisions. Verify current versions and APIs before implementation.

1. Klipper PID calibration source: https://github.com/Klipper3d/klipper/blob/master/klippy/extras/pid_calibrate.py  
   The implementation uses relay-style on/off heater control, records peaks, estimates `Ku`/`Tu` using Åström–Hägglund and applies Ziegler–Nichols. It does not define a five-setpoint/five-iteration submarine autotune.
2. Klipper PID calibration documentation: https://www.klipper3d.org/Config_checks.html#calibrate-pid-settings
3. Adafruit BNO055 library: https://github.com/adafruit/Adafruit_BNO055
4. BlueRobotics MS5837 library: https://github.com/bluerobotics/BlueRobotics_MS5837_Library
5. AlashFilter (optional filter library): https://github.com/Alash-electronics/AlashFilter
6. Arduino PID Library (optional PID implementation): https://github.com/br3ttb/Arduino-PID-Library

---

# 18. Open hardware facts that must be confirmed before final motor-mixer implementation

The supplied diagram and firmware do not fully establish the following:
- exact physical positions and thrust-axis orientation of M1–M6;
- whether all six ESCs are reversible;
- exact ESC neutral/arming pulse requirements;
- whether the fuel gauge and separate pressure sensor in the block diagram are installed, and their exact part numbers/interfaces;
- exact MS5837 variant (02BA vs 30BA);
- whether the BNO055 board is wired at address 0x28 or 0x29;
- whether the vehicle is positively, neutrally or negatively buoyant;
- whether the four vertical thrusters are arranged as a rectangular corner layout;
- desired safe response for loss of depth, IMU, communications or battery power.

Do not finalize mixer signs, PID gains, depth failsafe action or autotune limits until these are measured and recorded.

## Final architecture rule

**ESP32-S3 = sensors + filters + state + PID + mixer + safety + ESCs.**  
**Radxa = bridge + logging + optional services.**  
**Browser = display + operator commands + PID configuration + tuning review.**

This separation keeps the control loop deterministic and ensures that a browser, SSH tunnel or Radxa failure cannot become a software dependency inside the motor-control calculation.

---

# 19. Implementation status and USB compatibility update

## 19.1 Implemented PID structure

The firmware now includes a project-owned PID implementation with:

- independent depth, roll, pitch and yaw controller instances;
- fixed-rate updates with elapsed-time validation;
- derivative-on-measurement;
- derivative low-pass filtering;
- output saturation;
- conditional integration anti-windup;
- integrator reset and bumpless initialization;
- wrap-aware yaw error and yaw derivative handling;
- staged apply validation and independent loop enable state;
- NVS persistence under the `makar-pid` namespace;
- CRC validation and last-known-good load behavior for saved loop records.

The default configuration remains non-enabled. No closed-loop output is mixed into the ESC commands until the motor geometry, thruster signs and low-authority test envelope are confirmed.

## 19.2 USB protocol compatibility

The legacy line-oriented protocol remains unchanged:

```text
C,leftX,rightY,up,down,hold,auto
T,roll,pitch,yaw,ax,ay,az,depth,calSys,calGyro,calAccel,calMag
STOP
ZERO
```

Do not remove or rewrite these frames. New PID and configuration traffic is sent as separate versioned, line-delimited JSON objects with `v:1`. This allows existing controller and telemetry parsers to continue operating while PID clients use the new message types.

Supported JSON command types:

```text
pid_get
pid_set
setpoint
config_save
config_load
pid_reset
reset_integrator
autotune_abort
```

The Radxa bridge forwards only:

1. exact legacy `C/.../STOP/ZERO` lines;
2. JSON objects with protocol `v == 1`;
3. JSON types in the bridge allowlist;
4. JSON lines no longer than 512 bytes.

JSON PID state is published in separate `pid_telemetry` and `pid_config` lines. It must not replace the existing `T` frame.

## 19.3 Remaining vehicle-specific work

The following items are implementation tasks, not software defaults:

- add the exact physical thruster geometry and measured motor signs;
- add a mixer that converts PID outputs to six safe ESC demands;
- verify depth sign and the required vertical PID output sign;
- tune gain limits and setpoint limits per measured hardware;
- complete the five-level/five-cycle relay test state machine;
- add explicit NVS revision counters and reconnect/replay handling;
- add dashboard PID cards and apply/save/load controls;
- verify the MCU behavior for sensor loss, USB loss and browser loss;
- run propeller-removed, restrained and tethered-water validation.

## 19.4 PID activation gate

No loop may be enabled from the browser or by an external JSON command until all of these checks pass on the ESP32:

1. the loop sensor is present and fresh;
2. the loop configuration is CRC/schema valid;
3. output limits are inside the documented test envelope;
4. the vehicle is armed;
5. the 350 ms controller watchdog permits manual control;
6. the motor mixer has a verified geometry/sign table;
7. an independent operator and hardware kill path are available.
