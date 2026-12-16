// ================== control.h — IMU & Sensor-Takeover Turn Controller ==================
#pragma once
#include <Arduino.h>
#include <math.h>

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

#if __has_include("../imu/imu.h")
  #include "../imu/imu.h"
#else
  #include "imu.h"
#endif
#if __has_include("../motor/motor.h")
  #include "../motor/motor.h"
#else
  #include "motor.h"
#endif
#if __has_include("../sensors/sensors.h")
  #include "../sensors/sensors.h"
#elif __has_include("../sensors/sensor.h")
  #include "../sensors/sensor.h"
#else
  #include "sensors.h"
#endif

enum TurnSide : int8_t { TURN_LEFT = -1, TURN_RIGHT = 1 };
enum SensorColor : uint8_t { COLOR_BLACK = 0, COLOR_WHITE = 1 };

struct LineRead {
    SensorColor color[IR_SENSOR_COUNT]  = {};
    uint16_t    avgVal[IR_SENSOR_COUNT] = {};   // trimmed-mean calibrated value (0 = white, 1000 = black)
    uint8_t     whiteMask   = 0;                // bit i = 1 -> sensor i is WHITE
    uint8_t     whiteCount  = 0;
    uint8_t     blackCount  = 0;
    float       lineErr     = 0.0f;             // -3500..+3500, + = line to the right
    bool        hasWhite    = false;

    // Junction detection over the rolling last JUNC_WINDOW_SAMPLES (30) samples
    uint16_t    juncAvg[IR_SENSOR_COUNT] = {};  // 30-sample rolling mean per sensor
    uint8_t     juncWhiteMask = 0;              // bit i = 1 -> sensor i is WHITE over last 30 samples
    bool        juncReady     = false;          // true once 30 samples are in the rolling window
    float       juncConfL     = 0.0f;
    float       juncConfR     = 0.0f;
    bool        juncL         = false;          // true when 30-sample window confirms LEFT branch
    bool        juncR         = false;          // true when 30-sample window confirms RIGHT branch
};

class Control {
public:
    static constexpr uint8_t MAX_SAMPLES = CTRL_MAX_SAMPLES;

    int      defaultTurnSpeed  = CTRL_DEFAULT_TURN_SPEED;
    int      sensorAlignSpeed  = CTRL_SENSOR_ALIGN_SPEED;
    int      minTurnPwm        = CTRL_MIN_TURN_PWM;
    float    angleTolDeg       = CTRL_ANGLE_TOL_DEG;
    bool     useRawThreshold   = (IR_USE_RAW_THRESHOLD != 0);
    uint16_t rawWhiteThreshold = IR_RAW_WHITE_THRESHOLD;   // Raw mode: <= 450 us -> WHITE, > 450 us -> BLACK
    uint16_t whiteThreshold    = CTRL_WHITE_THRESHOLD;     // Calibrated mode: <= this -> WHITE
    uint16_t blackThreshold    = CTRL_BLACK_THRESHOLD;     // Calibrated mode: >= this -> BLACK
    float    lineCenterTol     = CTRL_LINE_CENTER_TOL;
    float    maxLockSearchDeg  = CTRL_MAX_LOCK_SEARCH_DEG; // cap blind rotation if line is missing
    uint8_t  detectSamples     = CTRL_DETECT_SAMPLES;
    uint8_t  takeoverSamples   = CTRL_TAKEOVER_SAMPLES;

    // Junction-only weighted confidence settings (defaults from config.h)
    float    juncOuterWeight   = JUNC_OUTER_WEIGHT;        // 0.67 -> S0 (left) and S7 (right)
    float    juncInnerWeight   = JUNC_INNER_WEIGHT;        // 0.33 -> S1 (left) and S6 (right)
    float    juncConfThreshold = JUNC_CONF_THRESHOLD;      // 0..1000 whiteness threshold
    uint8_t  juncWindowSamples = JUNC_WINDOW_SAMPLES;      // Runtime rolling window size (1..CTRL_MAX_JUNC_WIN)

    LineRead lastLine;                   // latest result, always current (publish this to the dashboard)
    void   (*tick)()  = nullptr;         // called inside every blocking loop (set to your telemetry publisher)
    uint32_t tickMs   = CTRL_TICK_MS;
    volatile bool abort = false;         // set true (e.g. from a web handler) to stop any blocking turn/lock at once

    Control() = default;
    Control(IMU& i, Motors& m, Sensors& s) { begin(i, m, s); }
    void begin(IMU& i, Motors& m, Sensors& s) { _imu = &i; _motors = &m; _sensors = &s; }
    void setJuncWindowSamples(uint8_t w) {
        w = constrain(w, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        if (w != juncWindowSamples) {
            juncWindowSamples = w;
            resetJuncWindow();
        }
    }
    void resetMedianFilter() {
        _medFill = 0; _medIdx = 0;
    }
    void resetJuncWindow() {
        _winIdx = 0; _winCount = 0;
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) _winSum[i] = 0;
        resetMedianFilter();
    }
    void resetHysteresis() { _prevMask = 0; resetJuncWindow(); }

    uint8_t getWinCount() const { return _winCount; }

    // Copy the rolling window oldest -> newest into caller arrays with relative timestamps (ms).
    uint8_t snapshotWindow(float outTimeMs[CTRL_MAX_JUNC_WIN],
                           uint16_t outVal[CTRL_MAX_JUNC_WIN][IR_SENSOR_COUNT],
                           uint32_t &outTotalUs) const {
        uint8_t cnt = _winCount;
        uint8_t cap = constrain(juncWindowSamples, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        if (cnt > cap) cnt = cap;
        if (cnt == 0) { outTotalUs = 0; return 0; }

        uint8_t start = (_winIdx + cap - cnt) % cap;
        uint32_t t0 = _winUs[start];
        uint32_t tLast = t0;
        for (uint8_t k = 0; k < cnt; k++) {
            uint8_t slot = (uint8_t)((start + k) % cap);
            uint32_t ts  = _winUs[slot];
            outTimeMs[k] = (float)(ts - t0) / 1000.0f;
            for (uint8_t ch = 0; ch < IR_SENSOR_COUNT; ch++) outVal[k][ch] = _win[slot][ch];
            tLast = ts;
        }
        outTotalUs = tLast - t0;
        return cnt;
    }

    // -------- Multi-sample white/black detector (robust 20% trimmed mean + hysteresis) --------
    // Normal line detection (color[], whiteMask, whiteCount, lineErr) works unchanged.
    // Junction wing detection adds weighted confidence: 67% S0/S7 + 33% S1/S6.
    LineRead detectLine(uint8_t samples = 0, bool evalJunc = true) {
        LineRead res;
        if (!_sensors) { res.blackCount = IR_SENSOR_COUNT; return res; }

        uint8_t n = (samples == 0) ? detectSamples : samples;
        if (n < 1) n = 1;
        if (n > MAX_SAMPLES) n = MAX_SAMPLES;

        uint16_t sampleBuf[IR_SENSOR_COUNT];
        uint8_t collected = 0;

        for (uint8_t s = 0; s < n; s++) {
            if (_imu && _imu->found) _imu->update(!evalJunc);
            if (useRawThreshold) _sensors->readRaw(sampleBuf);
            else                 _sensors->readCalibrated(sampleBuf);

            uint16_t capVal = useRawThreshold ? (uint16_t)QTRX_TIMEOUT_US : (uint16_t)1000;
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                uint16_t rawV = min(sampleBuf[i], capVal);
                uint16_t v    = filterMedian3(i, rawV);
                _sbuf[i][collected] = v;
                pushWinSample(i, v);
            }
            advanceMedian();
            advanceWin(micros());
            collected++;
            if (n >= 16 && (s & 7) == 7) {
                pump();
                yield();
            }
            if (abort) break;
        }

        if (collected == 0) { res.blackCount = IR_SENSOR_COUNT; return res; }

        // Discard 10% lowest and 10% highest outliers per sensor (total 20% trimmed;
        // at least 1 from each side when collected >= 3).
        uint8_t trim = 0;
        if (collected >= 10)     trim = collected / 10;
        else if (collected >= 3) trim = 1;
        uint8_t kept = collected - (uint8_t)(2 * trim);

        uint32_t wSum = 0, tSum = 0;
        uint16_t wT = whiteThreshold, bT = max(blackThreshold, (uint16_t)(wT + 1));   // guard: black > white
        uint16_t rT = rawWhiteThreshold;
        uint16_t rawWeightCeil = (uint16_t)(rT + 100);

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            uint16_t avg;
            if (trim > 0) {
                insertionSort(_sbuf[i], collected);
                uint32_t sum = 0;
                for (uint8_t k = trim; k < collected - trim; k++) sum += _sbuf[i][k];
                avg = (uint16_t)(sum / kept);
            } else {
                uint32_t sum = 0;
                for (uint8_t k = 0; k < collected; k++) sum += _sbuf[i][k];
                avg = (uint16_t)(sum / collected);
            }
            res.avgVal[i] = avg;

            bool white;
            if (useRawThreshold) {
                white = (avg <= rT);    // Pure raw threshold: <= 450 us -> WHITE, > 450 us -> BLACK
            } else {
                if      (avg <= wT) white = true;
                else if (avg >= bT) white = false;
                else                white = (_prevMask >> i) & 1;   // grey zone: keep old state
            }

            if (white) {
                res.color[i] = COLOR_WHITE;
                res.whiteMask |= (1U << i);
                res.whiteCount++;
                uint16_t w;
                if (useRawThreshold) {
                    w = (avg < rawWeightCeil) ? (uint16_t)(rawWeightCeil - avg) : 1;
                } else {
                    w = (avg < 1000) ? (uint16_t)(1000 - avg) : 1;
                }
                wSum += (uint32_t)i * 1000UL * w;
                tSum += w;
            } else {
                res.color[i] = COLOR_BLACK;
                res.blackCount++;
            }
        }
        _prevMask    = res.whiteMask;
        res.hasWhite = (res.whiteCount > 0);
        if (tSum > 0) res.lineErr = (float)(wSum / tSum) - 3500.0f;

        // Junction-only wing confidence (0 = pure black, 1000 = pure white):
        //   Left  = 67% S0 + 33% S1
        //   Right = 67% S7 + 33% S6
        // In raw mode, rawBlackRef (~2.85 * rawWhiteThreshold) aligns avg == rawWhiteThreshold
        // with JUNC_CONF_THRESHOLD (~650) so both wing sensors below 450 us reliably trigger.
        static_assert(IR_SENSOR_COUNT >= 4, "Need at least 4 IR sensors for junction confidence");
        auto rawToWhiteness = [&](uint16_t v) -> float {
            if (!useRawThreshold) return 1000.0f - (float)v;
            float ref = min(max((float)rT * 2.85f, 1.0f), (float)QTRX_TIMEOUT_US);
            float f = (ref - (float)v) / ref;
            return constrain(f * 1000.0f, 0.0f, 1000.0f);
        };
        if (evalJunc) {
            // Compute junction state from the rolling last juncWindowSamples (default 30) samples,
            // discarding 10% lowest + 10% highest outliers (total 20%) per channel.
            uint8_t cap = constrain(juncWindowSamples, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
            uint8_t wc  = (_winCount > 0) ? _winCount : 1;
            uint8_t wTrim = 0;
            if (wc >= 10)     wTrim = wc / 10;
            else if (wc >= 3) wTrim = 1;
            uint8_t wKept = wc - (uint8_t)(2 * wTrim);

            res.juncReady = (_winCount >= cap);
            res.juncWhiteMask = 0;
            uint16_t winTmp[CTRL_MAX_JUNC_WIN];
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                uint16_t ja;
                if (wTrim > 0) {
                    for (uint8_t k = 0; k < wc; k++) winTmp[k] = _win[k][i];
                    insertionSort(winTmp, wc);
                    uint32_t sum = 0;
                    for (uint8_t k = wTrim; k < wc - wTrim; k++) sum += winTmp[k];
                    ja = (uint16_t)(sum / wKept);
                } else {
                    ja = (uint16_t)(_winSum[i] / wc);
                }
                res.juncAvg[i] = ja;
                bool jw = useRawThreshold ? (ja <= rT) : (ja < bT);
                if (jw) res.juncWhiteMask |= (uint8_t)(1U << i);
            }

            // Higher confidence weight on outer S0 / S7 (75% S0 + 25% S1, 75% S7 + 25% S6)
            // AND require at least 2/3 white on the outer 3 sensors (S0..S2 for Left, S5..S7 for Right)
            // with the outermost tip (S0 / S7) white.
            static constexpr uint8_t LEFT3_MASK  = 0x07;  // S0, S1, S2
            static constexpr uint8_t RIGHT3_MASK = (uint8_t)(0x07U << (IR_SENSOR_COUNT - 3)); // S5, S6, S7
            uint8_t wingCntL = (uint8_t)__builtin_popcount(res.juncWhiteMask & LEFT3_MASK);
            uint8_t wingCntR = (uint8_t)__builtin_popcount(res.juncWhiteMask & RIGHT3_MASK);

            float wS0 = rawToWhiteness(res.juncAvg[0]);
            float wS1 = rawToWhiteness(res.juncAvg[1]);
            float wS6 = rawToWhiteness(res.juncAvg[IR_SENSOR_COUNT - 2]);
            float wS7 = rawToWhiteness(res.juncAvg[IR_SENSOR_COUNT - 1]);

            res.juncConfL = juncOuterWeight * wS0 + juncInnerWeight * wS1;
            res.juncConfR = juncOuterWeight * wS7 + juncInnerWeight * wS6;
            res.juncL     = res.juncReady && ((res.juncWhiteMask & 0x01) != 0) &&
                            (wingCntL >= JUNC_WING_MIN_WHITE) && (res.juncConfL >= juncConfThreshold);
            res.juncR     = res.juncReady && ((res.juncWhiteMask & (1U << (IR_SENSOR_COUNT - 1))) != 0) &&
                            (wingCntR >= JUNC_WING_MIN_WHITE) && (res.juncConfR >= juncConfThreshold);
        }

        lastLine = res;
        return res;
    }

    // -------- Pure IMU turn --------
    bool turnIMU(TurnSide side, float degrees, int turnSpeed = -1, uint32_t timeoutMs = CTRL_TURN_TIMEOUT_MS) {
        if (!_imu || !_motors || !_imu->found || degrees <= 0.0f) {
            if (_motors && !abort) _motors->brake();
            return false;
        }
        int   maxPwm    = constrain((turnSpeed > 0) ? turnSpeed : defaultTurnSpeed, 30, 255);
        int   baseFloor = min(minTurnPwm, maxPwm);
        float targetYaw = (float)side * fabsf(degrees);

        _imu->zeroYaw();
        _imu->update(true);

        uint32_t t0 = millis(), movingMs = t0, settleMs = 0;
        while (millis() - t0 < timeoutMs) {
            _imu->update(true);
            pump();
            if (abort) { _motors->brake(); return false; }
            float err = targetYaw - _imu->yawDeg;
            float gz  = _imu->gyroZ;

            if (fabsf(err) <= angleTolDeg && fabsf(gz) < 16.0f) {
                if (!abort) _motors->brake();
                if (settleMs == 0) settleMs = millis();
                if (millis() - settleMs >= 15) return true;
                delayMicroseconds(250); yield();
                continue;
            }
            settleMs = 0;

            if (fabsf(gz) > 15.0f) movingMs = millis();
            int stallBoost = min((int)((millis() - movingMs) / 15), 35);
            float cmd = err * CTRL_TURN_KP - gz * CTRL_TURN_KD;
            int pwm = constrain((int)roundf(cmd), -maxPwm, maxPwm);
            int floorPwm = min(baseFloor + stallBoost, maxPwm);
            if (abs(pwm) < floorPwm) pwm = (err > 0.0f) ? floorPwm : -floorPwm;

            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(pwm, -pwm);
            delayMicroseconds(250); yield();
        }
        _motors->brake();
        return false;
    }

    bool turnRight(float d = 90.0f, int sp = -1)  { return turnIMU(TURN_RIGHT, d, sp); }
    bool turnLeft(float d = 90.0f, int sp = -1)   { return turnIMU(TURN_LEFT,  d, sp); }
    bool turn180Right(int sp = -1)                { return turnIMU(TURN_RIGHT, 180.0f, sp); }
    bool turn180Left(int sp = -1)                 { return turnIMU(TURN_LEFT,  180.0f, sp); }

    // -------- 90-degree fake-turn line validator (2..6 contiguous white sensors including center S2..S5) --------
    bool isValidTurn90Line(const LineRead &lr) const {
        if (lr.whiteCount < CTRL_TURN90_MIN_WHITE || lr.whiteCount > CTRL_TURN90_MAX_WHITE) return false;
        if ((lr.whiteMask & (lr.whiteMask << 1)) == 0) return false;   // Require >= 2 adjacent white sensors
        if ((lr.whiteMask & 0x3C) == 0) return false;                  // Require at least one center sensor (S2..S5)
        return true;
    }

    // Confirm a real white line stays present on consecutive fresh reads after braking
    bool confirmTurn90Line(uint8_t checks = CTRL_TURN90_CONFIRM) {
        if (!_sensors) return false;
        if (checks < 1) checks = 1;
        resetMedianFilter();
        for (uint8_t k = 0; k < checks; k++) {
            if (_imu && _imu->found) _imu->update(true);
            LineRead lr = detectLine(takeoverSamples, false);
            pump();
            if (abort) return false;
            if (!isValidTurn90Line(lr)) return false;
        }
        return true;
    }

    // -------- 90-degree turn with fake-turn detection (NOT used for 180-degree turns) --------
    // Turns 90 deg toward `side`, checks for a real white line within +/-CTRL_TURN90_SEARCH_DEG around 90 deg
    // (74..106 deg). Returns true ONLY if a real line is confirmed; returns false (with exact net angle in
    // _imu->yawDeg) if no line exists so the caller can revert cleanly back to the original line.
    bool turn90ToLine(TurnSide side, float sensorStartDeg, int turnSpeed = -1,
                      uint32_t timeoutMs = CTRL_TURN_TIMEOUT_MS) {
        if (!_imu || !_motors || !_sensors || !_imu->found) {
            if (_motors && !abort) _motors->brake();
            return false;
        }
        sensorStartDeg = constrain(sensorStartDeg, 0.0f, 88.0f);
        int   maxPwm    = constrain((turnSpeed > 0) ? turnSpeed : defaultTurnSpeed, 30, 255);
        int   baseFloor = min(minTurnPwm, maxPwm);
        int   dir       = (side == TURN_RIGHT) ? 1 : -1;
        float targetYaw = (float)dir * 90.0f;

        resetMedianFilter();
        _imu->zeroYaw();
        _imu->update(true);

        static constexpr uint8_t CENTER4_MASK = 0x3C;  // S2..S5
        float    gapCheckDeg = min(20.0f, sensorStartDeg);
        uint8_t  gapCnt = 0;
        bool     gapSeen = false, caughtEarly = false;
        uint32_t t0 = millis(), movingMs = t0;

        while (millis() - t0 < timeoutMs) {
            _imu->update(true);
            pump();
            if (abort) { _motors->brake(); return false; }
            float turned = _imu->yawDeg * (float)dir;
            float remErr = targetYaw - _imu->yawDeg;

            if (turned >= gapCheckDeg) {
                LineRead lr = detectLine(turned >= sensorStartDeg ? takeoverSamples : 1, false);
                if (abort) { _motors->brake(); return false; }
                bool centerWhite = ((lr.whiteMask & CENTER4_MASK) != 0);
                if (!centerWhite) {
                    if (gapCnt < 255) gapCnt++;
                    if (gapCnt >= 2) gapSeen = true;   // Old line left center sensors
                } else {
                    gapCnt = 0;
                    if (gapSeen && turned >= sensorStartDeg && isValidTurn90Line(lr)) {
                        caughtEarly = true;
                        break;
                    }
                }
            }

            if (turned >= 90.0f - angleTolDeg) break;

            if (fabsf(_imu->gyroZ) > 15.0f) movingMs = millis();
            int stallBoost = min((int)((millis() - movingMs) / 20), 30);
            int floorPwm   = min(baseFloor + stallBoost, maxPwm);

            // Clamp magnitude strictly in the commanded turn direction so high D-term never reverses mid-turn
            float cmd = remErr * CTRL_TURN_KP - _imu->gyroZ * CTRL_TURN_KD;
            int mag = constrain((int)roundf(cmd * (float)dir), floorPwm, maxPwm);
            int pwm = dir * mag;
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(pwm, -pwm);
            delayMicroseconds(250); yield();
        }

        if (abort) { _motors->brake(); return false; }
        _motors->brake();
        uint32_t settleT0 = millis();
        while (millis() - settleT0 < 15) {
            _imu->update(true);
            delayMicroseconds(250);
        }
        if (abort) return false;

        // 1. Check right where we stopped (at early catch or at 90 deg)
        if (caughtEarly || (_imu->yawDeg * (float)dir) >= 90.0f - angleTolDeg - 4.0f) {
            if (confirmTurn90Line()) return true;
            if (abort) return false;
        }

        // 2. Tight bidirectional check around 90 deg: +16 deg forward (to ~106 deg), then -32 deg back (to ~74 deg).
        //    Uses stallBoost so low-speed search & wing nudges never stall on static friction.
        float    searchStartYaw = _imu->yawDeg;
        int      searchDir      = dir;
        bool     reversed       = false;
        float    fwdSpan        = CTRL_TURN90_SEARCH_DEG;
        float    revSpan        = CTRL_TURN90_SEARCH_DEG * 2.0f;
        int      searchBasePwm  = min(max(minTurnPwm, 45), maxPwm);
        uint32_t wingCatchMs    = 0;
        bool     wingNudgeDone  = false;
        uint32_t remMs          = max((uint32_t)CTRL_LOCK_MIN_TIMEOUT_MS, remaining(t0, timeoutMs));
        uint32_t st0            = millis();
        uint32_t sMovingMs      = st0;

        while (millis() - st0 < remMs) {
            _imu->update(true);
            LineRead lr = detectLine(takeoverSamples, false);
            pump();
            if (abort) { _motors->brake(); return false; }

            if (fabsf(_imu->gyroZ) > 12.0f) sMovingMs = millis();
            int sBoost = min((int)((millis() - sMovingMs) / 15), 30);
            int sPwm   = min(searchBasePwm + sBoost, maxPwm);

            if (isValidTurn90Line(lr)) {
                _motors->brake();
                uint32_t s2 = millis();
                while (millis() - s2 < 15) { _imu->update(true); delayMicroseconds(250); }
                if (abort) return false;
                if (confirmTurn90Line()) return true;
                wingCatchMs   = 0;
                wingNudgeDone = true;
                sMovingMs     = millis();
                // False/unstable spot: fall through to keep sweeping past it
            }
            if (!wingNudgeDone && lr.hasWhite && lr.whiteCount <= CTRL_TURN90_MAX_WHITE) {
                // Wing touched a potential line edge: nudge toward center once (max 140 ms) to lock S2..S5
                if (wingCatchMs == 0) wingCatchMs = millis();
                if (millis() - wingCatchMs < 140) {
                    int nudgeDir = (lr.lineErr >= 0.0f) ? 1 : -1;
                    _motors->setMotors(nudgeDir * sPwm, -nudgeDir * sPwm);
                    delayMicroseconds(250); yield();
                    continue;
                }
                wingNudgeDone = true; // Speckle / false glare: stop nudging and keep sweeping!
            } else if (!lr.hasWhite) {
                wingCatchMs   = 0;
            }

            float delta = (_imu->yawDeg - searchStartYaw) * (float)searchDir;
            if (!reversed && delta >= fwdSpan) {
                _motors->brake();
                searchDir      = -searchDir;
                searchStartYaw = _imu->yawDeg;
                reversed       = true;
                wingCatchMs    = 0;
                wingNudgeDone  = false;
                sMovingMs      = millis();
                continue;
            }
            if (reversed && delta >= revSpan) {
                _motors->brake();
                break;
            }
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(searchDir * sPwm, -searchDir * sPwm);
            delayMicroseconds(250); yield();
        }

        _motors->brake();
        uint32_t finT0 = millis();
        while (millis() - finT0 < 15) { _imu->update(true); delayMicroseconds(250); }
        return false;   // No line found -> fake 90-deg turn!
    }

    // -------- Revert a failed 90-degree turn back to the pre-turn heading / original line --------
    // If lockOriginalLine==true (a straight line was present before turning), snaps squarely back onto
    // that line near 0 deg (with +/-12 deg fine re-lock). Otherwise uses pure IMU back to exact 0 deg.
    bool revertTurnToLine(float turnedDeg, bool lockOriginalLine, int turnSpeed = -1,
                          uint32_t timeoutMs = CTRL_TURN_TIMEOUT_MS) {
        if (!_imu || !_motors || !_sensors || !_imu->found) {
            if (_motors && !abort) _motors->brake();
            return false;
        }
        float absDeg = fabsf(turnedDeg);
        if (absDeg <= 2.0f) {
            _motors->brake();
            return true;
        }

        TurnSide revSide   = (turnedDeg > 0.0f) ? TURN_LEFT : TURN_RIGHT;
        int      dir       = (revSide == TURN_RIGHT) ? 1 : -1;
        int      maxPwm    = constrain((turnSpeed > 0) ? turnSpeed : defaultTurnSpeed, 30, 255);
        int      baseFloor = min(minTurnPwm, maxPwm);

        if (!lockOriginalLine) {
            return turnIMU(revSide, absDeg, maxPwm, timeoutMs);
        }

        // Rotate back toward 0 deg, starting IR line catch within 15 deg of the original line
        float targetYaw  = (float)dir * absDeg;
        float catchStart = max(0.0f, absDeg - 15.0f);
        resetMedianFilter();
        _imu->zeroYaw();
        _imu->update(true);

        uint32_t t0 = millis(), movingMs = t0;
        bool locked = false;

        while (millis() - t0 < timeoutMs) {
            _imu->update(true);
            pump();
            if (abort) { _motors->brake(); return false; }
            float turned = _imu->yawDeg * (float)dir;
            float remErr = targetYaw - _imu->yawDeg;

            if (turned >= catchStart) {
                LineRead lr = detectLine(takeoverSamples, false);
                if (abort) { _motors->brake(); return false; }
                if (isValidTurn90Line(lr) && ((lr.whiteMask & 0x18) != 0) && fabsf(lr.lineErr) <= 600.0f) {
                    locked = true;
                    break;
                }
            }
            if (turned >= absDeg - angleTolDeg) break;

            if (fabsf(_imu->gyroZ) > 15.0f) movingMs = millis();
            int stallBoost = min((int)((millis() - movingMs) / 20), 30);
            int floorPwm   = min(baseFloor + stallBoost, maxPwm);

            float cmd = remErr * CTRL_TURN_KP - _imu->gyroZ * CTRL_TURN_KD;
            int mag = constrain((int)roundf(cmd * (float)dir), floorPwm, maxPwm);
            int pwm = dir * mag;
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(pwm, -pwm);
            delayMicroseconds(250); yield();
        }

        _motors->brake();
        if (abort) return false;
        uint32_t settleT0 = millis();
        while (millis() - settleT0 < 15) { _imu->update(true); delayMicroseconds(250); }
        if (locked) return true;

        // Not yet directly on the original line at 0 deg: do a small +/-12 deg sweep to snap onto it
        float    zeroYawRef = _imu->yawDeg;
        int      sDir       = dir;
        bool     rev2       = false;
        float    span1      = 12.0f, span2 = 24.0f;
        int      revBasePwm = min(max(minTurnPwm, 45), maxPwm);
        uint32_t st0        = millis();
        uint32_t rMovingMs  = st0;

        while (millis() - st0 < 700) {
            _imu->update(true);
            LineRead lr = detectLine(takeoverSamples, false);
            pump();
            if (abort) { _motors->brake(); return false; }
            if (fabsf(_imu->gyroZ) > 12.0f) rMovingMs = millis();
            int rBoost = min((int)((millis() - rMovingMs) / 15), 30);
            int rPwm   = min(revBasePwm + rBoost, maxPwm);

            if (isValidTurn90Line(lr) && ((lr.whiteMask & 0x18) != 0) && fabsf(lr.lineErr) <= 700.0f) {
                _motors->brake();
                return true;
            }
            float delta = (_imu->yawDeg - zeroYawRef) * (float)sDir;
            if (!rev2 && delta >= span1) {
                _motors->brake();
                sDir       = -sDir;
                zeroYawRef = _imu->yawDeg;
                rev2       = true;
                rMovingMs  = millis();
                continue;
            }
            if (rev2 && delta >= span2) {
                _motors->brake();
                break;
            }
            _motors->setMotors(sDir * rPwm, -sDir * rPwm);
            delayMicroseconds(250); yield();
        }

        // If original line wasn't present, return neatly to exact 0 deg via IMU
        float residual = _imu->yawDeg - targetYaw;
        if (fabsf(residual) > 2.5f && !abort) {
            TurnSide fixSide = (residual > 0.0f) ? TURN_LEFT : TURN_RIGHT;
            turnIMU(fixSide, fabsf(residual), maxPwm, 1000);
        }
        _motors->brake();
        return !abort;
    }

    // -------- IMU turn with sensor takeover (exits on line catch so PID centers while moving forward) --------
    // Set centerInPlace = true only if you explicitly want stationary in-place line centering.
    bool turnToLine(TurnSide side, float turnDeg, float sensorStartDeg,
                    int turnSpeed = -1, uint32_t timeoutMs = CTRL_TURN_TIMEOUT_MS,
                    bool centerInPlace = false) {
        if (!_imu || !_motors || !_sensors || !_imu->found) {
            if (_motors && !abort) _motors->brake();
            return false;
        }
        if (turnDeg <= 0.0f || sensorStartDeg < 0.0f || sensorStartDeg >= turnDeg) {
            Serial.println("[Control] Error: need 0 <= sensorStartDeg < turnDeg");
            if (!abort) _motors->brake();
            return false;
        }

        int   maxPwm    = constrain((turnSpeed > 0) ? turnSpeed : defaultTurnSpeed, 30, 255);
        int   baseFloor = min(minTurnPwm, maxPwm);
        int   dir       = (side == TURN_RIGHT) ? 1 : -1;
        float targetYaw = (float)dir * turnDeg;

        _imu->zeroYaw();
        _imu->update(true);

        uint8_t  gapCnt = 0;
        bool     gapSeen = false, newLine = false;
        uint32_t t0 = millis(), movingMs = t0;

        while (millis() - t0 < timeoutMs) {
            _imu->update(true);
            pump();
            if (abort) { _motors->brake(); return false; }
            float turned = fabsf(_imu->yawDeg);
            float remErr = targetYaw - _imu->yawDeg;

            if (turned >= sensorStartDeg) {
                LineRead lr = detectLine(takeoverSamples, false);
                if (abort) { _motors->brake(); return false; }
                if (!lr.hasWhite) {
                    if (gapCnt < 255) gapCnt++;
                    if (gapCnt >= 2) gapSeen = true;          // old line left the array
                } else {
                    gapCnt = 0;
                    if (gapSeen) { newLine = true; break; }   // first white after the gap = new line
                }
            }

            if (turned >= turnDeg - angleTolDeg) {            // full angle done
                if (!abort) _motors->brake();
                if (abort) return false;
                if (centerInPlace) return lockOnWhiteLine(dir, remaining(t0, timeoutMs));
                return acquireWhiteLine(dir, remaining(t0, timeoutMs));
            }

            if (fabsf(_imu->gyroZ) > 15.0f) movingMs = millis();
            int stallBoost = min((int)((millis() - movingMs) / 20), 30);
            int floorPwm   = min(baseFloor + stallBoost, maxPwm);

            float cmd = remErr * CTRL_TURN_KP - _imu->gyroZ * CTRL_TURN_KD;
            int pwm = constrain((int)roundf(cmd), -maxPwm, maxPwm);
            if (abs(pwm) < floorPwm) pwm = dir * floorPwm;
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(pwm, -pwm);
            delayMicroseconds(250); yield();
        }

        if (abort) { _motors->brake(); return false; }
        _motors->brake();
        if (newLine) {
            // Line already caught: hand off immediately so follow() centers while driving forward
            if (centerInPlace) return lockOnWhiteLine(dir, remaining(t0, timeoutMs));
            return true;
        }
        if (centerInPlace) return lockOnWhiteLine(dir, 800);
        return acquireWhiteLine(dir, 800);
    }

    // -------- Quick line acquisition without stationary centering wiggle --------
    // Returns true as soon as any sensor sees the white line (capped by maxLockSearchDeg),
    // letting forward PID follow() smoothly center the robot while moving forward.
    bool acquireWhiteLine(int fallbackDir = 1, uint32_t remTimeoutMs = 1000) {
        if (!_motors || !_sensors) return false;
        uint32_t t0 = millis();
        if (remTimeoutMs < CTRL_LOCK_MIN_TIMEOUT_MS) remTimeoutMs = CTRL_LOCK_MIN_TIMEOUT_MS;

        float searchStartYaw = (_imu && _imu->found) ? _imu->yawDeg : 0.0f;
        int   floorPwm       = min(minTurnPwm, sensorAlignSpeed);

        while (millis() - t0 < remTimeoutMs) {
            if (_imu && _imu->found) _imu->update(true);
            LineRead lr = detectLine(takeoverSamples, false);
            pump();
            if (abort) { _motors->brake(); return false; }

            if (lr.hasWhite) {
                _motors->brake();
                return true;
            }
            if (_imu && _imu->found && fabsf(_imu->yawDeg - searchStartYaw) >= maxLockSearchDeg) {
                _motors->brake();
                return false;
            }
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(fallbackDir * floorPwm, -fallbackDir * floorPwm);
            delay(2); yield();
        }
        _motors->brake();
        return false;
    }

    // -------- Centre on the white line using sensors only (blind search capped by angle) --------
    bool lockOnWhiteLine(int fallbackDir = 1, uint32_t remTimeoutMs = 1500) {
        if (!_motors || !_sensors) return false;
        uint32_t t0 = millis(), settleMs = 0;
        if (remTimeoutMs < CTRL_LOCK_MIN_TIMEOUT_MS) remTimeoutMs = CTRL_LOCK_MIN_TIMEOUT_MS;

        float searchStartYaw = (_imu && _imu->found) ? _imu->yawDeg : 0.0f;
        bool  trackingBlind  = false;
        int   floorPwm       = min(minTurnPwm, sensorAlignSpeed);

        while (millis() - t0 < remTimeoutMs) {
            if (_imu && _imu->found) _imu->update(true);
            LineRead lr = detectLine(detectSamples, false);
            pump();
            if (abort) { _motors->brake(); return false; }

            if (!lr.hasWhite) {
                if (_imu && _imu->found) {
                    if (!trackingBlind) { searchStartYaw = _imu->yawDeg; trackingBlind = true; }
                    if (fabsf(_imu->yawDeg - searchStartYaw) >= maxLockSearchDeg) {
                        _motors->brake();
                        return false;
                    }
                }
                if (abort) { _motors->brake(); return false; }
                _motors->setMotors(fallbackDir * floorPwm, -fallbackDir * floorPwm);
                settleMs = 0;
                delay(2); yield();
                continue;
            }
            trackingBlind = false;

            if (fabsf(lr.lineErr) <= lineCenterTol) {
                if (!abort) _motors->brake();
                if (settleMs == 0) settleMs = millis();
                if (millis() - settleMs >= 50) return true;
                delay(2); yield();
                continue;
            }
            settleMs = 0;

            int p = constrain((int)(fabsf(lr.lineErr) * 0.025f), floorPwm, sensorAlignSpeed);
            int signedP = (lr.lineErr > 0.0f) ? p : -p;   // + = line on the right -> spin right
            if (abort) { _motors->brake(); return false; }
            _motors->setMotors(signedP, -signedP);
            delay(2); yield();
        }
        _motors->brake();
        return false;
    }

private:
    IMU*     _imu     = nullptr;
    Motors*  _motors  = nullptr;
    Sensors* _sensors = nullptr;
    uint8_t  _prevMask = 0;
    uint32_t _lastTickMs = 0;
    uint16_t _sbuf[IR_SENSOR_COUNT][MAX_SAMPLES] = {};
    uint16_t _win[CTRL_MAX_JUNC_WIN][IR_SENSOR_COUNT] = {};
    uint32_t _winUs[CTRL_MAX_JUNC_WIN] = {};
    uint32_t _winSum[IR_SENSOR_COUNT] = {};
    uint8_t  _winIdx   = 0;
    uint8_t  _winCount = 0;
    uint16_t _medBuf[3][IR_SENSOR_COUNT] = {};
    uint8_t  _medFill  = 0;
    uint8_t  _medIdx   = 0;

    static uint16_t med3(uint16_t x, uint16_t y, uint16_t z) {
        if (x > y) { uint16_t t = x; x = y; y = t; }
        if (y > z) { uint16_t t = y; y = z; z = t; }
        if (x > y) { uint16_t t = x; x = y; y = t; }
        return y;
    }
    uint16_t filterMedian3(uint8_t ch, uint16_t val) {
        _medBuf[_medIdx][ch] = val;
        if (_medFill < 2) return val;
        uint8_t p1 = (uint8_t)((_medIdx + 2) % 3);
        uint8_t p2 = (uint8_t)((_medIdx + 1) % 3);
        return med3(_medBuf[_medIdx][ch], _medBuf[p1][ch], _medBuf[p2][ch]);
    }
    void advanceMedian() {
        _medIdx = (uint8_t)((_medIdx + 1) % 3);
        if (_medFill < 2) _medFill++;
    }

    void pushWinSample(uint8_t ch, uint16_t val) {
        uint8_t cap = constrain(juncWindowSamples, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        if (_winCount >= cap) _winSum[ch] -= _win[_winIdx][ch];
        _win[_winIdx][ch] = val;
        _winSum[ch] += val;
    }
    void advanceWin(uint32_t tsUs) {
        uint8_t cap = constrain(juncWindowSamples, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        _winUs[_winIdx] = tsUs;
        _winIdx = (uint8_t)((_winIdx + 1) % cap);
        if (_winCount < cap) _winCount++;
    }

    static void insertionSort(uint16_t* a, uint8_t n) {
        for (uint8_t i = 1; i < n; i++) {
            uint16_t key = a[i];
            int j = i - 1;
            while (j >= 0 && a[j] > key) {
                a[j + 1] = a[j];
                j--;
            }
            a[j + 1] = key;
        }
    }

    void pump() {
        if (tick && millis() - _lastTickMs >= tickMs) { _lastTickMs = millis(); tick(); }
    }
    static uint32_t remaining(uint32_t t0, uint32_t total) {
        uint32_t used = millis() - t0;
        return used >= total ? 0 : total - used;
    }
};
