# ProjectX — Basic Modular ESP32 Firmware Reference

Header-only C++ modules, control orchestration, and verification sketches for an ESP32-based line-following / maze-solving robot using a **QTRX-8** reflectance array, **LSM6DSO** 6-DOF IMU, **GA12-N20** quadrature encoders, and a **TB6612FNG** dual motor driver.

## Folder & File Layout

| Folder | File | Role |
| :--- | :--- | :--- |
| `imu/` | `imu.h`, `imu_test.ino` | LSM6DSO gyroscope driver & serial monitor yaw test |
| `encoder/` | `encoders.h`, `encoder_test.ino` | Native ESP32 quadrature encoder driver & distance-in-mm test |
| `sensors/` | `sensor.h`, `sensor_test.ino` | QTRX-8 reflectance driver with Median-of-3 & `BLACK_CUTOFF` normalization |
| `motor/` | `motor.h`, `motor_test.ino`, `motor_dashboard.ino` | TB6612FNG motor driver, basic test, and Wi-Fi D-pad dashboard |
| `control/` | `control.h`, `control_dashboard.ino` | IMU turn controller, white-line takeover/lock, line detector, & web dashboard |

## Hardware & Polarity Defaults

| Subsystem | Pins | Key Defaults |
| :--- | :--- | :--- |
| **QTRX-8 IR Array** | GPIOs `23, 13, 19, 18, 17, 16, 4, 15` (S0..S7, left to right) | `QTRX_TIMEOUT_US = 2500`, `BLACK_CUTOFF = 0.40f` |
| **LSM6DSO IMU (I2C)** | `SDA = 21`, `SCL = 22` | `IMU_I2C_ADDR = 0x6B` (fallback `0x6A`), `400 kHz`, `YAW_SIGN = -1.0f` |
| **Quadrature Encoders** | `L_A = 39`, `L_B = 36`, `R_A = 34`, `R_B = 35` | `ENC_L_DIR = -1`, `ENC_R_DIR = -1`, `30 mm` wheel, `30:1` gear, `7 CPR` |
| **TB6612FNG Motor Driver** | `PWMA = 32`, `AIN1 = 33`, `AIN2 = 25`<br>`PWMB = 14`, `BIN1 = 26`, `BIN2 = 27` | `LEFT_MOTOR_DIR = 1`, `RIGHT_MOTOR_DIR = 1` (`STBY` tied to `3.3V`) |

---

## 1. `imu.h`

Header-only LSM6DSO / LSM6DS-family gyroscope yaw integrator (`class IMU`).

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `begin()` | Public | Initializes I2C (`SDA=21`, `SCL=22`), probes `0x6B`/`0x6A` for a valid `WHO_AM_I` ID, resets the chip, disables the accelerometer, configures the Z-axis gyro to 416 Hz / 1000 dps, and raises I2C clock to 400 kHz. | None (`void`) | `bool` — `true` if IMU is detected and configured, `false` otherwise |
| `calibrate(samples)` | Public | Waits 400 ms for the chassis to settle, discards the first 35 samples, averages `samples` stationary Z-axis gyro readings to compute `gyroBias` and `lastSpread`, and resets `yawDeg` to `0.0f`. | `samples` (`int`, default `300`) — number of stationary samples to average | `bool` — `true` if at least 50 samples were collected, `false` otherwise |
| `update()` | Public | Checks the gyro data-ready bit (`0x1E`), reads raw Z-axis rate, subtracts `gyroBias`, scales to deg/s (`× 0.035 × YAW_SIGN`), applies a `0.45 dps` deadband, and integrates `yawDeg` via trapezoidal integration. | None (`void`) | `void` (updates public members `yawDeg` and `gyroZ` in-place) |
| `zeroYaw()` | Public | Resets integrated heading `yawDeg` and previous gyro rate to `0.0f` without recalibrating `gyroBias`. | None (`void`) | `void` |
| `writeReg(reg, val)` | Private | Writes a single configuration byte `val` to IMU register `reg` over I2C. | `reg` (`uint8_t`) — register address<br>`val` (`uint8_t`) — byte value to write | `void` |
| `readReg(reg)` | Private | Reads a single byte from IMU register `reg` over I2C. | `reg` (`uint8_t`) — register address | `uint8_t` — register byte value (`0` if I2C read fails) |
| `readGyroZRaw(out)` | Private | Burst-reads the 2-byte signed Z-axis gyro output (`0x26` low byte + `0x27` high byte) and combines them into `out`. | `out` (`int16_t&`) — reference receiving raw signed 16-bit gyro Z reading | `bool` — `true` if I2C burst succeeded, `false` otherwise |

---

## 2. `encoders.h`

Header-only native ESP32 FullQuad encoder reader using `IRAM_ATTR` interrupts (`class Encoders` + file-scope ISRs).

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `_isrEncL()` | Internal (ISR) | `IRAM_ATTR` interrupt handler that reads `GPIO_IN1_REG` directly and updates the left raw tick counter using the 4× quadrature lookup table `_ENC_QEM`. | None (`void`) | `void` (updates `volatile int32_t _encRawL`) |
| `_isrEncR()` | Internal (ISR) | `IRAM_ATTR` interrupt handler that reads `GPIO_IN1_REG` directly and updates the right raw tick counter using `_ENC_QEM`. | None (`void`) | `void` (updates `volatile int32_t _encRawR`) |
| `begin()` | Public | Sets encoder pins (34–39) as `INPUT`, samples initial A/B states, zeroes tick counts, and attaches `CHANGE` interrupts to all 4 channels. | None (`void`) | `void` |
| `reset()` | Public | Atomically zeroes both left and right raw encoder counters inside a FreeRTOS critical section. | None (`void`) | `void` |
| `getTicks(left, right)` | Public | Atomically reads both encoder tick counts and applies `ENC_L_DIR` and `ENC_R_DIR` polarity flags. | `left` (`int32_t&`) — reference for left ticks<br>`right` (`int32_t&`) — reference for right ticks | `void` (writes results to `left` and `right`) |
| `getTicksL()` | Public | Returns the current polarity-corrected left encoder tick count. | None (`void`) | `int32_t` — left encoder ticks |
| `getTicksR()` | Public | Returns the current polarity-corrected right encoder tick count. | None (`void`) | `int32_t` — right encoder ticks |
| `getDistMM(dL, dR, dAvg)` | Public | Converts left, right, and average encoder ticks to millimeters using `TICKS_PER_MM`. | `dL` (`float&`) — reference for left distance (mm)<br>`dR` (`float&`) — reference for right distance (mm)<br>`dAvg` (`float&`) — reference for average distance (mm) | `void` (writes results to `dL`, `dR`, and `dAvg`) |
| `getDistL()` | Public | Returns the left wheel travel distance in millimeters. | None (`void`) | `float` — left distance in mm |
| `getDistR()` | Public | Returns the right wheel travel distance in millimeters. | None (`void`) | `float` — right distance in mm |
| `getDistAvg()` | Public | Returns the average travel distance of both wheels in millimeters. | None (`void`) | `float` — average distance in mm |

---

## 3. `sensor.h`

Header-only 8-channel QTRX-RC reflectance sensor driver using parallel RC discharge timing, Median-of-3 spike rejection, and compressed-ceiling (`BLACK_CUTOFF`) normalization for optical crosstalk rejection (`class Sensors`).

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `readRaw(out)` | Public | Calls `readRawOnce(raw)` to measure raw RC discharge times (`0..2500 µs`) across all 8 sensors in parallel and optionally copies them into `out`. | `out` (`uint16_t[IR_SENSOR_COUNT]`, default `nullptr`) — optional destination array to receive raw µs values | `const uint16_t*` — pointer to internal `raw[8]` array (`0..2500 µs`) |
| `calibrate(durationMs)` | Public | Repeatedly captures 3 consecutive raw scans for `durationMs` milliseconds, filters each channel with `median3()` to reject ESP32 interrupt spikes, updates per-sensor `calMin[i]` and `calMax[i]`, and prints `calMin`, `calMax`, and `blackClamp` (`effectiveMax`) to Serial. | `durationMs` (`uint32_t`) — calibration sweep duration in milliseconds | `void` (updates `calMin[8]` and `calMax[8]` and prints to Serial) |
| `readCalibrated(out)` | Public | Calls `readRawOnce(raw)`, clamps each channel to `[calMin[i], effectiveMax(i)]`, and linearly maps it to `0..1000` (`0` = white, `1000` = solid black) so crosstalk dips clamp cleanly to `1000`. | `out` (`uint16_t[IR_SENSOR_COUNT]`, default `nullptr`) — optional destination array to receive normalized `0..1000` values | `const uint16_t*` — pointer to internal `calVal[8]` array (`0..1000`) |
| `readRawOnce(dst)` | Private | Drives all 8 QTRX pins `HIGH` for 12 µs to charge capacitors, switches them to `INPUT`, and polls `digitalRead()` until each pin discharges `LOW` or hits `QTRX_TIMEOUT_US`. | `dst` (`uint16_t[IR_SENSOR_COUNT]`) — destination array for one raw scan (µs) | `void` (writes discharge times into `dst`) |
| `effectiveMax(i)` | Private | Computes the compressed black ceiling `calMin[i] + (calMax[i] - calMin[i]) * BLACK_CUTOFF` for channel `i` (guaranteed `> calMin[i]`). | `i` (`uint8_t`) — sensor index (`0..7`) | `uint16_t` — effective black clamp threshold in µs |
| `median3(x, y, z)` | Private | Returns the middle value of 3 raw readings to eliminate single-sample timing spikes during calibration. | `x` (`uint16_t`), `y` (`uint16_t`), `z` (`uint16_t`) — three consecutive raw readings | `uint16_t` — median value |

---

## 4. `motor.h`

Header-only dual DC motor driver for the **TB6612FNG** (`class Motors`), compatible with ESP32 Arduino Core 2.x and 3.x.

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `begin()` | Public | Configures all 6 TB6612FNG control pins (`PWMA`, `AIN1`, `AIN2`, `PWMB`, `BIN1`, `BIN2`) as `OUTPUT` and calls `stop()`. | None (`void`) | `void` |
| `setMotors(leftPwm, rightPwm)` | Public | Constrains signed PWM inputs to `-255..+255`, stores `pwmL`/`pwmR`, applies `LEFT_MOTOR_DIR` and `RIGHT_MOTOR_DIR`, and drives both channels via `driveChannel()`. | `leftPwm` (`int`) — signed left motor PWM (`-255..+255`)<br>`rightPwm` (`int`) — signed right motor PWM (`-255..+255`) | `void` (updates `pwmL`, `pwmR` and motor outputs) |
| `stop()` | Public | Coast-stops both motors by setting `IN1=LOW`, `IN2=LOW`, and PWM to `0`, and resets `pwmL = pwmR = 0`. | None (`void`) | `void` |
| `brake()` | Public | Engages TB6612FNG active short-brake (`IN1=HIGH`, `IN2=HIGH`, PWM `0`) on both motors and resets `pwmL = pwmR = 0`. | None (`void`) | `void` |
| `driveChannel(in1, in2, pwmPin, spd)` | Private | Sets direction pins (`HIGH/LOW` for forward, `LOW/HIGH` for reverse, `LOW/LOW` for zero) and writes `abs(spd)` via `analogWrite()`. | `in1` (`uint8_t`) — direction pin 1<br>`in2` (`uint8_t`) — direction pin 2<br>`pwmPin` (`uint8_t`) — PWM output pin<br>`spd` (`int`) — signed speed (`-255..+255`) | `void` |

---

## 5. `control.h`

Header-only turn and white-line orchestration layer (`class Control`) combining `IMU`, `Motors`, and `Sensors`. Automatically zeroes IMU yaw (`zeroYaw()`) before each turn.

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `Control()` / `Control(imuRef, motorsRef, sensorsRef)` | Public | Default constructor or convenience constructor that calls `begin()`. | Optional `imuRef` (`IMU&`), `motorsRef` (`Motors&`), `sensorsRef` (`Sensors&`) | `Control` instance |
| `begin(imuRef, motorsRef, sensorsRef)` | Public | Binds references to the `IMU`, `Motors`, and `Sensors` objects used by the controller. | `imuRef` (`IMU&`)<br>`motorsRef` (`Motors&`)<br>`sensorsRef` (`Sensors&`) | `void` |
| `detectLine(samples)` | Public | Samples calibrated IR readings `samples` times (default `detectSamples = 5`, clamped `1..9`), applies a trimmed mean when `samples >= 3` while keeping IMU updated, classifies each channel as `COLOR_WHITE` or `COLOR_BLACK`, and computes white-line centroid error (`lineErr`). | `samples` (`uint8_t`, default `0` to use `detectSamples`) — number of reads (`1..9`) | `LineRead` struct (`color[8]`, `avgVal[8]`, `whiteMask`, `whiteCount`, `blackCount`, `lineErr`, `hasWhite`) |
| `turnIMU(side, degrees, turnSpeed, timeoutMs)` | Public | Zeroes IMU yaw, runs a closed-loop PD turn toward `side` (`TURN_LEFT` / `TURN_RIGHT`) by `degrees` at up to `turnSpeed` PWM, and brakes once settled within `angleTolDeg`. | `side` (`TurnSide`) — `TURN_LEFT` or `TURN_RIGHT`<br>`degrees` (`float`) — positive turn angle<br>`turnSpeed` (`int`, default `-1` for `defaultTurnSpeed`) — max PWM<br>`timeoutMs` (`uint32_t`, default `4500`) — safety timeout in ms | `bool` — `true` if target angle reached and settled, `false` otherwise |
| `turnRight(degrees, turnSpeed)` | Public | Wrapper calling `turnIMU(TURN_RIGHT, degrees, turnSpeed)`. | `degrees` (`float`, default `90.0f`)<br>`turnSpeed` (`int`, default `-1`) | `bool` — result of `turnIMU()` |
| `turnLeft(degrees, turnSpeed)` | Public | Wrapper calling `turnIMU(TURN_LEFT, degrees, turnSpeed)`. | `degrees` (`float`, default `90.0f`)<br>`turnSpeed` (`int`, default `-1`) | `bool` — result of `turnIMU()` |
| `turn180Right(turnSpeed)` | Public | Wrapper calling `turnIMU(TURN_RIGHT, 180.0f, turnSpeed)` (`+180°`). | `turnSpeed` (`int`, default `-1`) | `bool` — result of `turnIMU()` |
| `turn180Left(turnSpeed)` | Public | Wrapper calling `turnIMU(TURN_LEFT, 180.0f, turnSpeed)` (`-180°`). | `turnSpeed` (`int`, default `-1`) | `bool` — result of `turnIMU()` |
| `turnToLine(side, turnDeg, sensorStartDeg, turnSpeed, timeoutMs)` | Public | Enforces `0 <= sensorStartDeg < turnDeg`, zeroes IMU yaw, turns up to `turnDeg` at `turnSpeed`, begins checking `detectLine(takeoverSamples)` once `turnedDeg >= sensorStartDeg`, and hands off to `lockOnWhiteLine()` as soon as white is detected. | `side` (`TurnSide`)<br>`turnDeg` (`float`) — max IMU turn angle<br>`sensorStartDeg` (`float`) — angle at which IR detection starts (`< turnDeg`)<br>`turnSpeed` (`int`, default `-1`)<br>`timeoutMs` (`uint32_t`, default `4500`) | `bool` — `true` if white line was detected and centered, `false` if invalid angles, timeout, or no white line found |
| `lockOnWhiteLine(fallbackDir, remTimeoutMs)` | Public | Independently uses `detectLine(detectSamples)` to rotate gently (`sensorAlignSpeed`) until the white-line centroid is centered within `lineCenterTol` and brakes. | `fallbackDir` (`int`, default `1`) — spin sign (`1` or `-1`) if white line is briefly lost<br>`remTimeoutMs` (`uint32_t`, default `1500`) — alignment window in ms | `bool` — `true` if centered and settled on the white line, `false` on timeout |

---

## 6. Test Sketches & Dashboards

### `imu_test.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `setup()` | Global | Starts Serial at 115200 baud, initializes the LSM6DSO via `imu.begin()`, halts if not found, and runs `imu.calibrate()`. | None (`void`) | `void` |
| `loop()` | Global | Calls `imu.update()` continuously and prints `Yaw` (deg) and `GyroZ` (dps) every 100 ms. | None (`void`) | `void` |

### `encoder_test.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `setup()` | Global | Starts Serial at 115200 baud, initializes quadrature encoder interrupts via `enc.begin()`, and prints `TICKS_PER_MM`. | None (`void`) | `void` |
| `loop()` | Global | Reads left, right, and average distances via `enc.getDistMM()` and prints them in mm every 100 ms. | None (`void`) | `void` |

### `sensor_test.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `setup()` | Global | Starts Serial at 115200 baud, prints `"beginning test"` for 4 s, prints live raw values while recording `calMin`/`calMax` for 10 s, and prints the sensor-wise calibration table at 14 s. | None (`void`) | `void` |
| `loop()` | Global | Continuously reads normalized `0..1000` sensor values via `ir.readCalibrated(cal)` and prints them prefixed with `"normalised -----"` every 150 ms. | None (`void`) | `void` |

### `motor_test.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `setup()` | Global | Initializes Serial and `motors.begin()`, then runs a timed direction check: Forward (`100, 100`) for 1.5 s, `brake()` for 1 s, Reverse (`-100, -100`) for 1.5 s, and `stop()`. | None (`void`) | `void` |
| `loop()` | Global | Empty (test sequence runs once in `setup()`). | None (`void`) | `void` |

### `motor_dashboard.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `handleRoot()` | Global | Serves the embedded HTML/JS D-pad motor control dashboard (`INDEX_HTML`) at `http://192.168.4.1/`. | None (`void`) | `void` (HTTP `200 text/html`) |
| `handleDrive()` | Global | Parses HTTP query args `dir` (`fwd`, `back`, `left`, `right`, `stop`) and `pwm` (`40..255`), calls `motors.setMotors()` or `motors.brake()`, updates the failsafe timestamp, and replies with `"pwmL / pwmR"`. | None (`void`, reads `server.arg("dir")` and `server.arg("pwm")`) | `void` (HTTP `200 text/plain`) |
| `setup()` | Global | Initializes Serial and `motors.begin()`, starts Wi-Fi AP (`LMS_PROJECTX_AP` / `projectx123`), registers `/` and `/drive` routes, and starts the HTTP server on port 80. | None (`void`) | `void` |
| `loop()` | Global | Processes incoming HTTP requests via `server.handleClient()` and triggers `motors.brake()` if no heartbeat arrives within `MANUAL_TIMEOUT_MS` (400 ms). | None (`void`) | `void` |

### `control_dashboard.ino`

| Function | Scope | Work / Description | Input & Input Type | Output & Output Type |
| :--- | :--- | :--- | :--- | :--- |
| `_median3u16(x, y, z)` | Global (static) | Returns the median of three `uint16_t` readings for 360° calibration spike filtering. | `x`, `y`, `z` (`uint16_t`) | `uint16_t` — median value |
| `_sensorsReadMedian3(a, b, c)` | Global (static) | Captures three raw IR scans via `sensors.readRaw()` into arrays `a`, `b`, and `c`. | `a`, `b`, `c` (`uint16_t[IR_SENSOR_COUNT]`) | `void` |
| `calibrateSensors360(spinPwm, timeoutMs)` | Global | Zeroes IMU yaw, rotates the robot ~360° using `imu.yawDeg`, and updates per-sensor `calMin` / `calMax` from median-of-3 raw IR readings before braking. | `spinPwm` (`int`, default `85`)<br>`timeoutMs` (`uint32_t`, default `9000`) | `void` (updates `sensors.calMin`/`calMax` and `lastStatus`) |
| `handleRoot()` | Global | Serves the HTML/JS web dashboard (`INDEX_HTML`) with IMU turn controls, white-line stick toggle, manual D-pad, 360° IR calibration button, and 8-sensor W/B readout. | None (`void`) | `void` (HTTP `200 text/html`) |
| `handleTurn()` | Global | Parses `dir`, `deg`, `pwm`, `stick`, and `start` query parameters and executes either `ctrl.turnToLine()` or `ctrl.turnIMU()`. | None (`void`, reads HTTP query args) | `void` (HTTP `200 text/plain` status) |
| `handleManual()` | Global | Parses `dir` and `pwm` query parameters for independent manual driving via `motors.setMotors()` / `motors.brake()` and resets the manual failsafe timer. | None (`void`, reads HTTP query args) | `void` (HTTP `200 text/plain` status) |
| `handleCal360()` | Global | Parses `pwm` query arg and triggers `calibrateSensors360(pwm)`. | None (`void`, reads `server.arg("pwm")`) | `void` (HTTP `200 text/plain` status) |
| `handleState()` | Global | Updates IMU, runs `ctrl.detectLine(3)`, and returns a JSON payload with `yaw`, white/black counts (`w`, `b`), `status`, per-sensor `colors` (`"W"`/`"B"`), and `vals`. | None (`void`) | `void` (HTTP `200 application/json`) |
| `setup()` | Global | Initializes Serial, `motors`, and `imu` (with calibration), starts the Wi-Fi AP (`LMS_PROJECTX_AP` / `projectx123`), registers HTTP routes, and starts the web server. | None (`void`) | `void` |
| `loop()` | Global | Handles HTTP clients, updates IMU yaw, and enforces the `MANUAL_TIMEOUT_MS` (400 ms) auto-brake failsafe during manual driving. | None (`void`) | `void` |