// ================== config.h — Centralized Hardware & Algorithm Configuration ==================
// Single source of truth for all pins, robot geometry, sensor settings, line/junction detection,
// turn controller tuning, and dry-run defaults. Automatically included by all module headers.
#pragma once
#include <Arduino.h>

// ============================================================================================
// 0. SYSTEM & COMPETITION MODE
// ============================================================================================
#ifndef WIFI_ENABLED
#define WIFI_ENABLED              1    // 1 = Web dashboard AP ON; 0 = Competition Mode (Wi-Fi OFF, push button only)
#endif

// ============================================================================================
// 1. MOTOR DRIVER (TB6612FNG)
// ============================================================================================
#define PIN_PWMA                 32
#define PIN_AIN1                 33
#define PIN_AIN2                 25
#define PIN_PWMB                 14
#define PIN_BIN1                 26
#define PIN_BIN2                 27
#define LEFT_MOTOR_DIR            1    // Flip to -1 if left wheel runs backward
#define RIGHT_MOTOR_DIR           1    // Flip to -1 if right wheel runs backward

// ============================================================================================
// 2. IMU (LSM6DSO / LSM6DSx via I2C)
// ============================================================================================
#define PIN_I2C_SDA              21
#define PIN_I2C_SCL              22
#define IMU_I2C_ADDR           0x6B    // Auto-probes 0x6B then 0x6A
#define IMU_I2C_INIT_FREQ    100000
#define IMU_I2C_FREQ         400000
#define YAW_SIGN              -1.0f    // Flip sign if clockwise rotation gives negative yaw
#define IMU_CAL_SAMPLES         150
#define IMU_CAL_DISCARD          35
#define IMU_CAL_SETTLE_MS       150
#define IMU_GYRO_SENS_DPS    0.035f    // 1000 dps FS -> 35 mdps/LSB
#define IMU_GYRO_DEADBAND_DPS 0.45f    // Stationary noise deadband (deg/s)
#define IMU_MAX_DT_S          0.15f    // Ignore stale dt spikes after pauses

// ============================================================================================
// 3. QUADRATURE ENCODERS & CHASSIS GEOMETRY
// ============================================================================================
// Note: GPIO 34-39 are input-only with no internal pull-ups (external pull-ups required)
#define PIN_ENC_L_A              39
#define PIN_ENC_L_B              36
#define PIN_ENC_R_A              34
#define PIN_ENC_R_B              35
#define ENC_L_DIR                -1    // Flip to 1 if left encoder counts backward
#define ENC_R_DIR                -1    // Flip to 1 if right encoder counts backward
#define WHEEL_DIAMETER_MM     30.0f
#define GEAR_RATIO            30.0f
#define ENCODER_CPR            7.0f
#define TICKS_PER_MM          ((ENCODER_CPR * 4.0f * GEAR_RATIO) / (PI * WHEEL_DIAMETER_MM))

// ============================================================================================
// 4. IR REFLECTANCE ARRAY (Pololu QTRX-8RC)
// ============================================================================================
#define IR_SENSOR_COUNT           8
#define QTRX_TIMEOUT_US        2500    // Full-range QTRX-RC discharge timeout used for calibration (us)
#define QTRX_FAST_TIMEOUT_US    750    // Fast runtime cutoff (~1250-1350 Hz); editable on dashboard (400..2500)
#define QTRX_CHARGE_US           10    // Min spec capacitor charge pulse width (us)
#define IR_MIN_CAL_SPREAD_US    100    // Per-channel min (calMax - calMin) to count as calibrated
#define IR_NORM_MIN_SPREAD_US    50    // Min spread guard inside readCalibrated()
static constexpr uint8_t IR_PINS[IR_SENSOR_COUNT] = { 23, 13, 19, 18, 17, 16, 4, 15 };

// ============================================================================================
// 5. LINE DETECTION, JUNCTION CONFIDENCE & TURN CONTROLLER (control.h)
// ============================================================================================
#define CTRL_MAX_SAMPLES        120
#define CTRL_DEFAULT_TURN_SPEED  60
#define CTRL_SENSOR_ALIGN_SPEED  65
#define CTRL_MIN_TURN_PWM        35    // Lowered so Turn / Cal PWM can run smoothly below 55
#define CTRL_ANGLE_TOL_DEG     1.5f
#define IR_USE_RAW_THRESHOLD      0    // 0 = calibrated 1/t conductance 0..1000; 1 = raw us threshold
#define IR_RAW_WHITE_THRESHOLD  450    // Raw mode: avg <= 450 us -> WHITE, > 450 us -> BLACK
#define CTRL_WHITE_THRESHOLD    430    // Calibrated mode: <= this (0..1000) -> WHITE
#define CTRL_BLACK_THRESHOLD    480    // Calibrated mode: >= this (0..1000) -> BLACK (50-pt hysteresis 430-480)
#define CTRL_LINE_CENTER_TOL 300.0f
#define CTRL_MAX_LOCK_SEARCH_DEG 40.0f // Cap blind spin during line lock if line is missing
#define CTRL_DETECT_SAMPLES      10    // Default Follow Smpl = 10
#define CTRL_TAKEOVER_SAMPLES    10
#define CTRL_TICK_MS             30
#define CTRL_TURN_KP           2.4f
#define CTRL_TURN_KD          0.14f
#define CTRL_TURN_TIMEOUT_MS   4500
#define CTRL_LOCK_MIN_TIMEOUT_MS 600
#define CTRL_TURN90_SEARCH_DEG  16.0f  // Tight +/-16 deg search window around 90 deg (74..106 deg) for fake-turn test
#define CTRL_TURN90_CONFIRM        2   // Consecutive braked reads required to confirm a real line after 90 deg turn
#define CTRL_TURN90_MIN_WHITE      3   // Min contiguous white sensors (3..5) for a real line on 90 deg turn
#define CTRL_TURN90_MAX_WHITE      5   // Max white sensors (3..5; rejects 1-2 speckles & 6-8 glare wash)

// Junction-only wing confidence (other line-following/PID/END logic stays unchanged):
//   Left  branch confidence = 75% S0 whiteness + 25% S1 whiteness  (0..1000) + >=2/3 of (S0,S1,S2) white
//   Right branch confidence = 75% S7 whiteness + 25% S6 whiteness  (0..1000) + >=2/3 of (S5,S6,S7) white
#define JUNC_OUTER_WEIGHT     0.75f    // Higher confidence weight on outer tips S0 (left) and S7 (right)
#define JUNC_INNER_WEIGHT     0.25f    // Inner wing weight on S1 (left) and S6 (right)
#define JUNC_CONF_THRESHOLD  650.0f    // 0..1000 scale (65% weighted whiteness -> branch seen)
#define JUNC_WING_MIN_WHITE       2    // Require at least 2 of 3 wing sensors (S0..S2 or S5..S7) white
#define CTRL_MAX_JUNC_WIN        60    // Hard cap on rolling junction/print sample buffer
#define JUNC_WINDOW_SAMPLES      20    // Default rolling window size (last 20 samples) for junction L/R
#define JUNC_TRIGGER_HITS         2    // Consecutive follow() frames required to trigger junction
#define JUNC_MID_MIN_WHITE        3    // Min white sensors out of mid 4 (S2..S5) required to trigger junction
#define JUNC_CRAWL_LR_MM       25.0f   // Only latch L/R in crawl() during first 25 mm (cross-bar width)

// ============================================================================================
// 6. DRY RUN / MAZE EXPLORER DEFAULTS (dryRun.h)
// ============================================================================================
#define DR_MAX_J                 64
#define DR_MAX_STEPS            128    // Max stored moves (every L/R corner + split S/L/R) with distances
#define DR_ROUTE_STR            512    // String buffer for formatted route (e.g. L:410,R:295,S:310)
#define DR_REPLAY_DIST_TOL_MM  80.0f   // Actual-run blanking margin before each stored turn distance (mm)
#define DR_LOG_N                 12
#define DR_LOG_W                 64
#define DR_TICK_MS               40

#define DR_DEFAULT_KP        0.024f
#define DR_DEFAULT_KI          0.0f
#define DR_DEFAULT_KD         0.25f
#define DR_DEFAULT_BASE_SPEED   100
#define DR_DEFAULT_CREEP_SPEED   70
#define DR_DEFAULT_TURN_SPEED    60    // Overall turn speed (90/180 deg & U-turns)
#define DR_DEFAULT_CAL_TURN_SPEED 40   // Separate turn speed used during IR calibration (+/-45 deg)
#define DR_DEFAULT_MAX_PWM      200
#define DR_DEFAULT_DECIDE_MM 100.0f    // After detection: check Straight (S) starting here
#define DR_DEFAULT_MOVE_MM   150.0f    // After detection: brake + turn here (axle over node)
#define DR_DEFAULT_TURN_START_DEG   80.0f
#define DR_DEFAULT_UTURN_START_DEG 160.0f
#define DR_DEFAULT_END_BOX_MM 150.0f   // Continuous all-white distance (15 cm = 150 mm) to declare END box
#define DR_DEFAULT_DEAD_END_MM 12.0f   // Initial line-loss distance before 10 cm dead-end check
#define DR_DEAD_END_CHECK_MM  100.0f   // Extra forward distance (10 cm) to check if line resumes before U-turn
#define DR_DEAD_END_TIMEOUT_MS 2500    // Safety timeout (ms) for the 10 cm dead-end forward check
#define DR_DEFAULT_BLANK_MM    45.0f
#define DR_DEFAULT_YAW_KP       4.0f
#define DR_DEFAULT_MATCH_TOL_MM 90.0f
#define DR_DEFAULT_RUN_SPEED    120
#define DR_DEFAULT_RUN_CREEP     80
#define DR_DEFAULT_FOLLOW_SAMPLES   10
#define DR_DEFAULT_TAKEOVER_SAMPLES 10
#define DR_DEFAULT_JUNC_SAMPLES     10
#define DR_DEFAULT_CAL_SAMPLES       9
#define DR_DEFAULT_WIN_SAMPLES      20    // Default dashboard Win Smpl (rolling junction + print burst count)
#define DR_DEFAULT_IR_TIMEOUT_US   QTRX_FAST_TIMEOUT_US  // Default dashboard IR Timeout (us)

#define DR_CAL_SWIPE_DEG      45.0f    // Sweep +/-45 deg across the line for IR calibration
#define DR_CAL_SWIPE_COUNT        2    // Number of full +/-45 deg swipes before returning to 0 deg
#define DR_CAL_TOL_DEG         2.0f    // Angle tolerance at each swipe reversal
#define DR_CAL_TAPER_SPAN_DEG 10.0f    // Deceleration taper window on final return to 0 deg
#define DR_CAL_TIMEOUT_MS         0    // 0 = no time limit (calibrates until all +/-45 x2 legs finish or E-STOP)
#define DR_CAL_MIN_SPREAD_US    200
#define DR_CAL_MAX_SAMPLES     2048    // Heap-allocated calibration buffer per channel (auto-compacts stride)
#define DR_CAL_TRIM_PCT           5    // Discard 5% lowest + 5% highest (10% total) after sorting
#define DR_END_BOX_GT_WHITE       6    // Require > 6 white sensors (7 or 8) for 15 cm END box
#define DR_END_BOX_MISS_TOL       4    // Consecutive non-all-white frames before resetting END-box counter
#define DR_SOFT_START_MS        120    // Fast smooth acceleration ramp from standstill (ms)
#define DR_SOFT_START_MIN_PWM    45    // Starting PWM at beginning of soft-start ramp
#define DR_YAW_HOLD_KI         1.5f    // Light integral trim on IMU yaw-hold to cancel motor asymmetry
#define DR_STALL_TIMEOUT_MS    1200    // Wheel-stall watchdog timeout (ms)
#define DR_STALL_MIN_MM        5.0f    // Min encoder travel required within DR_STALL_TIMEOUT_MS
#define DR_CRAWL_TIMEOUT_MS    6000    // Safety timeout for junction crawl (ms)
#define DR_MAX_SEG_MM        6000.0f   // Runaway segment guard (mm)
