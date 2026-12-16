// ================== dryRun.h — DFS dry-run explorer (no dashboard code, reusable) ==================
// Follow line (PID) -> junction seen (67% S0/S7 + 33% S1/S6 confidence) -> drive on 100 mm (decide L/S/R)
// -> 150 mm (axle over node) -> turn with IMU + IR takeover -> repeat. Dead end / loop -> U-turn and backtrack.
// Stops on END box. Uses: Control, Motors, IMU, Sensors, Encoders. White line on dark floor.
#pragma once
#include <Arduino.h>
#include <math.h>
#include <new>
#include <stdarg.h>
#include <freertos/semphr.h>

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

#if __has_include("../control/control.h")
  #include "../control/control.h"
#else
  #include "control.h"
#endif
#if __has_include("../encoder/encoder.h")
  #include "../encoder/encoder.h"
#elif __has_include("../encoder/encoders.h")
  #include "../encoder/encoders.h"
#else
  #include "encoder.h"
#endif

enum DryState : uint8_t { DR_IDLE, DR_CALIB, DR_RUN, DR_DONE, DR_EXHAUSTED, DR_ESTOP, DR_ERROR };

// ---- tunables (defaults come from config.h; edit live from the dashboard) ----
struct DryParams {
    float   kp              = DR_DEFAULT_KP;
    float   ki              = DR_DEFAULT_KI;
    float   kd              = DR_DEFAULT_KD;
    int     baseSpeed       = DR_DEFAULT_BASE_SPEED;
    int     creepSpeed      = DR_DEFAULT_CREEP_SPEED;
    int     turnSpeed       = DR_DEFAULT_TURN_SPEED;
    int     calTurnSpeed    = DR_DEFAULT_CAL_TURN_SPEED;
    int     maxPwm          = DR_DEFAULT_MAX_PWM;
    float   decideMm        = DR_DEFAULT_DECIDE_MM;
    float   moveMm          = DR_DEFAULT_MOVE_MM;
    float   turnStartDeg    = DR_DEFAULT_TURN_START_DEG;
    float   uTurnStartDeg   = DR_DEFAULT_UTURN_START_DEG;
    float   endBoxMm        = DR_DEFAULT_END_BOX_MM;
    float   deadEndMm       = DR_DEFAULT_DEAD_END_MM;
    float   blankMm         = DR_DEFAULT_BLANK_MM;
    float   yawKp           = DR_DEFAULT_YAW_KP;
    float   matchTolMm      = DR_DEFAULT_MATCH_TOL_MM;
    int     runSpeed        = DR_DEFAULT_RUN_SPEED;
    int     runCreep        = DR_DEFAULT_RUN_CREEP;
    uint8_t followSamples   = DR_DEFAULT_FOLLOW_SAMPLES;
    uint8_t takeoverSamples = DR_DEFAULT_TAKEOVER_SAMPLES;
    uint8_t juncSamples     = DR_DEFAULT_JUNC_SAMPLES;
    uint8_t calSamples      = DR_DEFAULT_CAL_SAMPLES;
    uint8_t  juncWinSamples  = DR_DEFAULT_WIN_SAMPLES;
    uint16_t irTimeoutUs     = DR_DEFAULT_IR_TIMEOUT_US;
};

// ---- everything a dashboard needs (read-only for the UI) ----
struct DryInfo {
    DryState state = DR_IDLE;
    char     status[56] = "Idle";
    uint8_t  hdg = 0;                  // absolute heading 0..3 (0 = start heading, +1 = clockwise)
    bool     retreat = false;          // true while backtracking
    int16_t  px = 0, py = 0;           // dead-reckoned position (mm)
    uint8_t  nJ = 0, sp = 0;           // junctions known / stack depth
    float    segMm = 0, err = 0, pTerm = 0, iTerm = 0, dTerm = 0;
    char     junc[72]  = "--";         // last junction detected
    char     stack[200] = "";          // "#0[LR>R] #1[LSR>S]"  = junction id [options>chosen]
    char     path[DR_ROUTE_STR] = "";  // live winning path with detection distances (e.g. L:410,R:295)
    char     route[DR_ROUTE_STR] = ""; // stored route with distances used by the actual run
    char     log[DR_LOG_N][DR_LOG_W] = {};
    uint16_t logSeq = 0;
};

class DryRun {
public:
    DryParams p;
    DryInfo   info;
    void   (*tick)() = nullptr;        // called often (throttled) so a dashboard can publish `info`
    uint32_t tickMs  = DR_TICK_MS;
    int      ledPin  = -1;             // lit at END

    DryRun(IMU& i, Motors& m, Sensors& s, Encoders& e, Control& c) : _imu(i), _m(m), _s(s), _e(e), _c(c) { _pmx = xSemaphoreCreateMutex(); }

    void emergencyStop() {
        _c.abort = true;
        _m.brake();
    }

    DryParams getStaged()                     { lock(); DryParams c = _pend; unlock(); return c; }
    void      stageParams(const DryParams &n) { lock(); _pend = n; _pendFlag = true; unlock(); }
    void      loadParams(const DryParams &n)  { p = n; _pend = n; syncControlSamples(); }
    void      applyPending() {
        if (!_pmx) return;
        bool changed = false;
        lock();
        if (_pendFlag) { p = _pend; _pendFlag = false; changed = true; }
        unlock();
        if (changed) syncControlSamples();
    }
    const char* route() const { return _route; }
    bool      hasRoute() const { return _routeValid; }
    void      setRoute(const char *r) {
        parseRouteString(r);
        formatSteps(_routeSteps, _routeLen, _route, sizeof(_route));
        _routeValid = true;
        strncpy(info.route, _route, sizeof(info.route) - 1);
        info.route[sizeof(info.route) - 1] = 0;
    }

    bool calibrateIMU(bool keepRoute = true) {
        _m.brake();
        info.state = DR_CALIB;
        setStatus("Calibrating IMU (keep bot still)...");
        pumpNow();
        bool ok = _imu.calibrate();
        _imu.zeroYaw();
        info.state = DR_IDLE;
        setStatus(ok ? "IMU calibrated & zeroed" : "ERR: IMU calibration failed");
        if (!keepRoute) { _routeValid = false; _route[0] = 0; info.route[0] = 0; }
        pumpNow();
        return ok;
    }

    void resetState(bool clearRoute = true, bool recalImu = true) {
        _c.abort = false;
        _m.brake();
        _e.reset();
        _c.resetHysteresis();
        _nJ = 0; _sp = 0; _hdg = 0; _px = 0; _py = 0; _retreat = false;
        _justTurned = false; _rollingStart = false;
        info.segMm = info.err = info.pTerm = info.iTerm = info.dTerm = 0;
        info.stack[0] = 0;
        info.path[0]  = 0;
        strcpy(info.junc, "--");
        memset(info.log, 0, sizeof(info.log));
        info.logSeq = 0;
        _nSteps = 0; _carryMm = 0.0f;
        if (clearRoute) {
            _routeValid = false;
            _routeLen = 0;
            _route[0]   = 0;
            info.route[0] = 0;
        }
        if (ledPin >= 0) digitalWrite(ledPin, LOW);
        syncInfo();
        if (recalImu) {
            calibrateIMU(!clearRoute);
            setStatus("Reset complete (IMU zeroed)");
        } else {
            _imu.zeroYaw();
            info.state = DR_IDLE;
            setStatus("Reset complete");
        }
        logf("System reset");
        pumpNow();
    }

    // ---------- +/-45 deg x2 swipe IR calibration ----------
    // Sweeps +45 -> -45 -> +45 -> -45 -> 0 deg while recording median-of-3 raw min/max
    // across all 8 sensors, returning back to center over the line.
    bool calibrate360(int spinPwm = -1, uint32_t timeoutMs = DR_CAL_TIMEOUT_MS) {
        _c.abort = false;
        applyPending();
        _m.brake();
        _c.resetHysteresis();
        info.state = DR_CALIB;
        setStatus("Calibrating IMU before +/-45 swipe...");
        pumpNow();
        if (!_imu.calibrate()) {
            return fail("ERR: IMU calibration failed");
        }

        // Backup existing calibration so an abort or failed swipe never wipes good bounds
        uint16_t oldMin[IR_SENSOR_COUNT], oldMax[IR_SENSOR_COUNT];
        memcpy(oldMin, _s.calMin, sizeof(oldMin));
        memcpy(oldMax, _s.calMax, sizeof(oldMax));

        setStatus("Calibrating IR: +/-45 deg swipe x2");
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            _s.calMin[i] = QTRX_TIMEOUT_US;
            _s.calMax[i] = 0;
        }

        _imu.zeroYaw();
        _imu.update();

        int maxSpin = constrain(spinPwm > 0 ? spinPwm : p.calTurnSpeed, 30, 220);
        int minSpin = constrain(_c.minTurnPwm, 30, maxSpin);
        const float taperSpan = DR_CAL_TAPER_SPAN_DEG;

        // Build waypoint sequence: (+45, -45) repeated DR_CAL_SWIPE_COUNT times, then return to 0
        constexpr uint8_t NUM_LEGS = (uint8_t)(DR_CAL_SWIPE_COUNT * 2 + 1);
        float targets[NUM_LEGS];
        for (uint8_t s = 0; s < DR_CAL_SWIPE_COUNT; s++) {
            targets[s * 2]     =  DR_CAL_SWIPE_DEG;
            targets[s * 2 + 1] = -DR_CAL_SWIPE_DEG;
        }
        targets[NUM_LEGS - 1] = 0.0f;

        uint16_t win[3][IR_SENSOR_COUNT];
        uint8_t  winFill = 0;
        uint8_t  winIdx  = 0;
        struct CalBufGuard {
            uint16_t* ptr = nullptr;
            uint16_t  cap = 0;
            ~CalBufGuard() { delete[] ptr; }
        } calBuf;
        calBuf.cap = DR_CAL_MAX_SAMPLES;
        calBuf.ptr = new (std::nothrow) uint16_t[(size_t)IR_SENSOR_COUNT * calBuf.cap];
        if (!calBuf.ptr) {
            calBuf.cap = 256;
            calBuf.ptr = new (std::nothrow) uint16_t[(size_t)IR_SENSOR_COUNT * calBuf.cap];
        }
        auto calAt = [&](uint8_t ch, uint16_t idx) -> uint16_t& { return calBuf.ptr[(size_t)ch * calBuf.cap + idx]; };
        uint16_t calCnt = 0;
        uint16_t calStride = 1, calSeen = 0;

        uint32_t t0 = millis();
        bool full = true;
        uint8_t nCal = constrain(p.calSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);

        for (uint8_t leg = 0; leg < NUM_LEGS && !_c.abort; leg++) {
            float target = targets[leg];
            bool  isLast = (leg == NUM_LEGS - 1);
            uint32_t movingMs = millis();
            bool reached = false;

            while ((timeoutMs == 0 || (millis() - t0 < timeoutMs)) && !_c.abort) {
                _imu.update(true);
                float err = target - _imu.yawDeg;
                bool passed = isLast ? (fabsf(err) <= DR_CAL_TOL_DEG)
                                     : ((target > 0.0f) ? (_imu.yawDeg >= target - DR_CAL_TOL_DEG)
                                                        : (_imu.yawDeg <= target + DR_CAL_TOL_DEG));
                if (passed) { reached = true; break; }

                if (fabsf(_imu.gyroZ) > 12.0f) movingMs = millis();
                int stallBoost = min((int)((millis() - movingMs) / 20), 30);
                int floorPwm   = min(minSpin + stallBoost, maxSpin);

                int cmdPwm = maxSpin;
                if (isLast && fabsf(err) < taperSpan) {
                    float frac = fabsf(err) / taperSpan;
                    cmdPwm = floorPwm + (int)roundf((maxSpin - floorPwm) * frac);
                }
                if (cmdPwm < floorPwm) cmdPwm = floorPwm;
                int signedPwm = (err > 0.0f) ? cmdPwm : -cmdPwm;

                if (_c.abort) break;
                _m.setMotors(signedPwm, -signedPwm);

                for (uint8_t k = 0; k < nCal; k++) {
                    _imu.update(true);
                    bool kPassed = isLast ? (fabsf(target - _imu.yawDeg) <= DR_CAL_TOL_DEG)
                                          : ((target > 0.0f) ? (_imu.yawDeg >= target - DR_CAL_TOL_DEG)
                                                             : (_imu.yawDeg <= target + DR_CAL_TOL_DEG));
                    if (kPassed) { reached = true; break; }

                    const uint16_t* cur = _s.readRaw(nullptr, QTRX_TIMEOUT_US);
                    memcpy(win[winIdx], cur, sizeof(win[0]));
                    winIdx = (winIdx + 1) % 3;
                    if (winFill < 3) winFill++;

                    if (winFill >= 3) {
                        bool take = ((calSeen++ % calStride) == 0);
                        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                            uint16_t m = med3(win[0][i], win[1][i], win[2][i]);
                            _s.raw[i] = m;
                            if (calBuf.ptr) {
                                if (take && calCnt < calBuf.cap) calAt(i, calCnt) = m;
                            } else {
                                if (m < _s.calMin[i]) _s.calMin[i] = m;
                                if (m > _s.calMax[i]) _s.calMax[i] = m;
                            }
                        }
                        if (calBuf.ptr && take) {
                            calCnt++;
                            if (calCnt >= calBuf.cap) {
                                uint16_t half = calCnt / 2;
                                for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                                    for (uint16_t j = 0; j < half; j++) calAt(i, j) = calAt(i, (uint16_t)(j * 2));
                                }
                                calCnt = half;
                                calStride = (uint16_t)min((int)calStride * 2, 64);
                            }
                        }
                    }
                    if ((k & 7) == 7) {
                        pump();
                        yield();
                        if (_c.abort) break;
                    }
                }
                if (reached || _c.abort) break;
                pump();
                yield();
            }

            if (!reached) { full = false; break; }
            // Continuous reversal between +/-45 legs (no brake/pause); only brake at the very end
            if (isLast) _m.brake();
        }

        _m.brake();
        if (_c.abort) {
            memcpy(_s.calMin, oldMin, sizeof(oldMin));
            memcpy(_s.calMax, oldMax, sizeof(oldMax));
            return stopped();
        }

        uint32_t settleStart = millis();
        while (millis() - settleStart < 30) {
            _imu.update(true);
            delay(2);
        }

        // Sort each channel's calibration history and discard 5% lowest + 5% highest (10% total)
        uint16_t trimCnt = 0;
        if (calBuf.ptr && calCnt > 0) {
            trimCnt = (calCnt >= 20) ? (uint16_t)((calCnt * DR_CAL_TRIM_PCT) / 100U)
                                     : ((calCnt >= 3) ? 1 : 0);
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                sortU16(&calBuf.ptr[(size_t)i * calBuf.cap], calCnt);
                _s.calMin[i] = calAt(i, trimCnt);
                _s.calMax[i] = calAt(i, (uint16_t)(calCnt - 1 - trimCnt));
            }
        }

        uint16_t minSpread = 65535; uint8_t worst = 0;
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            uint16_t sp = _s.calMax[i] > _s.calMin[i] ? _s.calMax[i] - _s.calMin[i] : 0;
            if (sp < minSpread) { minSpread = sp; worst = i; }
        }
        char b[56];
        bool ok = full && minSpread >= DR_CAL_MIN_SPREAD_US;
        if (!ok) {
            memcpy(_s.calMin, oldMin, sizeof(oldMin));
            memcpy(_s.calMax, oldMax, sizeof(oldMax));
        }
        _c.resetHysteresis();

        Serial.print("IR calMin: ");
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { Serial.print(_s.calMin[i]); Serial.print(' '); }
        Serial.print("| calMax: ");
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { Serial.print(_s.calMax[i]); Serial.print(' '); }
        Serial.println();

        if (!full)         snprintf(b, sizeof(b), "Cal TIMEOUT at %.1f deg", _imu.yawDeg);
        else if (!ok)      snprintf(b, sizeof(b), "CAL WEAK: S%u spread %u us", worst, minSpread);
        else               snprintf(b, sizeof(b), "IR cal (%u smpl, -%u/%u trim, sp %u)", calCnt, trimCnt, trimCnt, minSpread);
        info.state = DR_IDLE;
        setStatus(b);
        logf("%s", b);
        pumpNow();
        return ok;
    }

    bool hasValidIRCal() const {
        return _c.useRawThreshold || _s.isCalibrated();
    }

    struct SampleTrace {
        uint32_t seq     = 0;
        uint8_t  count   = 0;
        uint32_t totalUs = 0;
        bool     locked  = false;          // true after BURST CAPTURE or JUNCTION snapshot (until resumed)
        char     tag[28] = "LIVE";
        float    timeMs[CTRL_MAX_JUNC_WIN] = {};
        uint16_t val[CTRL_MAX_JUNC_WIN][IR_SENSOR_COUNT] = {};
    };
    SampleTrace trace;

    void unlockLiveTrace() {
        trace.locked = false;
        snapshotRollingWindow("LIVE", false);
    }

    // Copy Control's rolling window into trace so dashboard & Serial can inspect the exact last N samples
    void snapshotRollingWindow(const char *tag, bool lockTrace) {
        trace.count = _c.snapshotWindow(trace.timeMs, trace.val, trace.totalUs);
        strncpy(trace.tag, tag, sizeof(trace.tag) - 1);
        trace.tag[sizeof(trace.tag) - 1] = 0;
        trace.locked = lockTrace;
        trace.seq++;
    }

    // Collect a fresh max-speed back-to-back burst of p.juncWinSamples (default 30),
    // and print all samples + exact timestamps without Serial overhead distorting the timing.
    void collectAndPrintSamples(uint8_t requested = 0) {
        _c.abort = false;
        applyPending();
        uint8_t n = requested > 0 ? requested : p.juncWinSamples;
        n = constrain(n, (uint8_t)1, (uint8_t)CTRL_MAX_JUNC_WIN);
        bool useCal = (!_c.useRawThreshold && _s.isCalibrated());
        uint16_t buf[IR_SENSOR_COUNT];

        trace.count = 0;
        trace.totalUs = 0;
        strncpy(trace.tag, useCal ? "BURST (cal)" : "BURST (raw us)", sizeof(trace.tag) - 1);
        trace.tag[sizeof(trace.tag) - 1] = 0;

        uint32_t tStartUs = micros();
        for (uint8_t s = 0; s < n; s++) {
            if (useCal) _s.readCalibrated(buf);
            else        _s.readRaw(buf);
            uint32_t dtUs = micros() - tStartUs;
            trace.timeMs[s] = dtUs / 1000.0f;
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) trace.val[s][i] = buf[i];
            trace.count = s + 1;
            trace.totalUs = dtUs;
            if (_c.abort) break;
        }
        trace.locked = true;
        trace.seq++;

        float hz = (trace.totalUs > 0) ? ((float)trace.count * 1e6f / (float)trace.totalUs) : 0.0f;
        Serial.printf("=== Captured %u IR samples (%s) in %.2f ms (%.0f Hz) ===\n",
                      trace.count, trace.tag, trace.totalUs / 1000.0f, hz);
        for (uint8_t s = 0; s < trace.count; s++) {
            Serial.printf("  #%02u [+%6.2f ms]: %4u %4u %4u %4u %4u %4u %4u %4u\n",
                          s + 1, trace.timeMs[s],
                          trace.val[s][0], trace.val[s][1], trace.val[s][2], trace.val[s][3],
                          trace.val[s][4], trace.val[s][5], trace.val[s][6], trace.val[s][7]);
        }
        logf("Sampled %u in %.2f ms (%.0f Hz)", trace.count, trace.totalUs / 1000.0f, hz);
        setStatus("Samples captured");
        pumpNow();
    }


    bool run() {
        _c.abort = false;
        applyPending(); _replay = false; syncSpeeds();
        if (!hasValidIRCal()) return fail("Calibrate IR sensors first");

        _c.resetHysteresis();
        _routeValid = false; _routeLen = 0; _route[0] = 0; info.route[0] = 0;
        _nJ = 0; _sp = 0; _nSteps = 0; _carryMm = 0.0f;
        _hdg = 0; _px = _py = 0; _retreat = false;
        _justTurned = false; _rollingStart = false;
        memset(info.log, 0, sizeof(info.log)); info.logSeq = 0;
        info.stack[0] = 0; info.path[0] = 0; strcpy(info.junc, "--");
        info.state = DR_RUN; syncInfo();

        setStatus("Zeroing IMU...");
        pumpNow();
        if (!_imu.calibrate()) return fail("ERR: IMU calibration failed");
        _imu.zeroYaw();

        setStatus("Running: following line");
        if (ledPin >= 0) digitalWrite(ledPin, LOW);
        logf("Dry run started (LSRB)");

        for (;;) {
            applyPending(); syncSpeeds();
            Ev e = follow();
            if (e == EV_ABORT) return stopped();
            if (e == EV_FAULT) return fail(_faultMsg[0] ? _faultMsg : "ERR: Follow fault");
            if (e == EV_END) {
                logf("Goal reached (END box: %.0f mm)", p.endBoxMm);
                saveWinningRoute();
                return finish(DR_DONE, "END box reached - LED on");
            }
            if (e == EV_LOST) {
                logf("Dead end (no reverse, %.0f mm) -> 180 U-turn", info.segMm);
                _retreat = true; syncInfo();
                if (!deadEndUTurn()) return halted();
                continue;
            }
            bool L, S, R;
            int c = crawl(L, S, R);
            if (c == 2) return stopped();
            if (c == 4) return fail(_faultMsg[0] ? _faultMsg : "ERR: Crawl fault");
            if (c == 1) {
                logf("Goal reached (END box)");
                saveWinningRoute();
                return finish(DR_DONE, "END box reached - LED on");
            }
            uint16_t detMm = (uint16_t)constrain((int)roundf(_d0 + _carryMm), 0, 60000);
            if (!node(_e.getDistAvg(), detMm, L, S, R)) return halted();
        }
    }

    bool replay() {
        if (!_routeValid) return fail("No route - do a dry run first");
        if (!hasValidIRCal()) return fail("Calibrate IR sensors first");
        _c.abort = false;
        applyPending(); _replay = true; syncSpeeds();
        _c.resetHysteresis();
        _hdg = 0; _px = _py = 0; _retreat = false; _justTurned = false; _rollingStart = false;
        memset(info.log, 0, sizeof(info.log)); info.logSeq = 0;
        info.state = DR_RUN; info.stack[0] = 0; strcpy(info.junc, "--");
        strncpy(info.path, _route, sizeof(info.path) - 1); info.path[sizeof(info.path) - 1] = 0;
        syncInfo();

        setStatus("Zeroing IMU...");
        pumpNow();
        if (!_imu.calibrate()) return fail("ERR: IMU calibration failed");
        _imu.zeroYaw();

        setStatus("Replay: following route");
        if (ledPin >= 0) digitalWrite(ledPin, LOW);
        logf("Replay started (%u steps) | %s", _routeLen, _route[0] ? _route : "(straight)");
        static const char K[] = "SRBL";
        uint8_t ri = 0;
        float   remDistMm = (ri < _routeLen) ? (float)_routeSteps[0].distMm : 0.0f;

        for (;;) {
            applyPending(); syncSpeeds();
            float   gateMm   = p.blankMm;
            float   passSMm  = -1.0f;
            uint8_t sideMask = 0; // All turns complete -> ignore L/R until END box

            if (ri < _routeLen) {
                const RouteStep &st = _routeSteps[ri];
                float tol = constrain(max((float)DR_REPLAY_DIST_TOL_MM, remDistMm * 0.15f),
                                      (float)DR_REPLAY_DIST_TOL_MM, 140.0f);
                if (remDistMm > 0.0f) {
                    gateMm = max(p.blankMm, remDistMm - tol);
                }
                if (st.move == 'L') {
                    sideMask = 1; // Only trigger on Left
                } else if (st.move == 'R') {
                    sideMask = 2; // Only trigger on Right
                } else {
                    sideMask = 3; // Split Straight ('S'): trigger on L or R
                    if (remDistMm > 0.0f) passSMm = remDistMm + tol;
                }
            }

            Ev e = follow(gateMm, sideMask, passSMm);
            if (e == EV_ABORT) return stopped();
            if (e == EV_FAULT) return fail(_faultMsg[0] ? _faultMsg : "ERR: Follow fault");
            if (e == EV_END) {
                logf("Goal reached (END box: %.0f mm)", p.endBoxMm);
                return finish(DR_DONE, "Replay done - END box, LED on");
            }
            if (e == EV_PASS_S && ri < _routeLen && _routeSteps[ri].move == 'S') {
                // Robot already rolled straight past an 'S' split without braking -> auto-advance & keep distance synced!
                float passedD = _e.getDistAvg();
                float expectedEndOfS = remDistMm + max(p.moveMm, p.decideMm);
                float overshoot = passedD - expectedEndOfS;
                logf("Replay #%u: S passed @%.0fmm -> auto-sync", (unsigned)(ri + 1), passedD);
                snprintf(info.junc, sizeof(info.junc), "Step %u/%u: S (auto-sync @%.0fmm)",
                         (unsigned)(ri + 1), (unsigned)_routeLen, passedD);
                ri++;
                if (ri < _routeLen) {
                    float nextD = (float)_routeSteps[ri].distMm;
                    remDistMm = (nextD > 0.0f) ? max(0.0f, nextD - overshoot) : 0.0f;
                } else {
                    remDistMm = 0.0f;
                }
                _rollingStart = true; // Keep rolling at full runSpeed without soft-ramp
                syncInfo();
                continue;
            }
            if (e == EV_LOST) return fail("Replay: unexpected dead end");

            if (ri >= _routeLen) return fail("Replay: unexpected junction after route end");
            const RouteStep &st = _routeSteps[ri];
            const char *q = strchr(K, st.move);
            if (!q) return fail("Replay: invalid route char");
            uint8_t rel = (uint8_t)(q - K);
            uint8_t dir = (uint8_t)((_hdg + rel) & 3);

            bool L, S, R;
            bool fastStraight = (rel == 0);
            int c = crawl(L, S, R, fastStraight);
            if (c == 2) return stopped();
            if (c == 4) return fail(_faultMsg[0] ? _faultMsg : "ERR: Crawl fault");
            if (c == 1) { logf("Goal reached (END box)"); return finish(DR_DONE, "Replay done - END box, LED on"); }

            float segDone = _e.getDistAvg();
            logf("Replay #%u/%u: %c @%.0fmm (exp %.0fmm)",
                 (unsigned)(ri + 1), (unsigned)_routeLen, st.move, _d0, remDistMm);
            snprintf(info.junc, sizeof(info.junc), "Step %u/%u: %c @%.0fmm (exp %.0fmm)",
                     (unsigned)(ri + 1), (unsigned)_routeLen, st.move, _d0, remDistMm);
            syncInfo();

            if (rel == 0) {
                // Fast no-stop Straight pass-through completed exact moveMm -> reset encoder & roll into next segment
                ri++;
                remDistMm = (ri < _routeLen) ? (float)_routeSteps[ri].distMm : 0.0f;
                _rollingStart = true;
                _e.reset();
                continue;
            }

            bool allowRev = (rel == 1 || rel == 3); // 90 deg only; 180 deg untouched
            TurnRes tr = tryTurnTo(dir, allowRev, S);
            if (tr == TURN_NO_LINE) {
                // Early fake turn reverted back onto the straight line -> subtract distance already driven & retry!
                if (remDistMm > 0.0f) remDistMm = max(0.0f, remDistMm - segDone);
                logf("Replay: fake %c reverted (rem %.0fmm) -> retry #%u", st.move, remDistMm, (unsigned)(ri + 1));
                continue;
            }
            if (tr != TURN_OK) return halted();
            ri++;
            remDistMm = (ri < _routeLen) ? (float)_routeSteps[ri].distMm : 0.0f;
        }
    }

private:
    enum Ev : uint8_t { EV_JUNC, EV_LOST, EV_END, EV_PASS_S, EV_FAULT, EV_ABORT };
    struct Junction  { int16_t x, y; uint8_t open, tried, parentDir, arr; };
    struct Frame     { uint8_t j, took, stepIdx; uint16_t arrDistMm; };
    struct RouteStep { char move; uint16_t distMm; };

    IMU& _imu; Motors& _m; Sensors& _s; Encoders& _e; Control& _c;
    Junction  _J[DR_MAX_J]; Frame _st[DR_MAX_J];
    RouteStep _steps[DR_MAX_STEPS];
    RouteStep _routeSteps[DR_MAX_STEPS];
    uint8_t   _nJ = 0, _sp = 0, _nSteps = 0, _routeLen = 0, _hdg = 0;
    int       _px = 0, _py = 0;
    bool      _retreat = false, _trigL = false, _trigR = false;
    bool      _firstSample = true, _justTurned = false, _rollingStart = false;
    float     _d0 = 0, _carryMm = 0.0f, _allWhiteStart = -1.0f, _integ = 0, _lastErr = 0, _dFilt = 0, _corr = 0, _yawInteg = 0;
    uint8_t   _allWhiteMiss = 0;
    uint32_t  _holdLastUs = 0;
    char      _faultMsg[48] = "";
    uint32_t  _lastTick = 0, _rampStartMs = 0;
    char      _route[DR_ROUTE_STR] = "";
    bool      _routeValid = false, _replay = false;
    int      _base = DR_DEFAULT_BASE_SPEED, _creep = DR_DEFAULT_CREEP_SPEED;
    DryParams _pend; volatile bool _pendFlag = false; SemaphoreHandle_t _pmx = nullptr;
    void lock()   { if (_pmx) xSemaphoreTake(_pmx, portMAX_DELAY); }
    void unlock() { if (_pmx) xSemaphoreGive(_pmx); }
    void syncControlSamples() {
        _c.detectSamples   = constrain(p.followSamples,   (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
        _c.takeoverSamples = constrain(p.takeoverSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
        _c.setJuncWindowSamples(p.juncWinSamples);
        _s.activeTimeoutUs = constrain(p.irTimeoutUs, (uint16_t)400, (uint16_t)QTRX_TIMEOUT_US);
    }
    void syncSpeeds() {
        _base  = _replay ? p.runSpeed : p.baseSpeed;
        _creep = _replay ? p.runCreep : p.creepSpeed;
        syncControlSamples();
    }

    static void sortU16(uint16_t* a, uint16_t n) {
        for (uint16_t gap = n >> 1; gap > 0; gap >>= 1) {
            for (uint16_t i = gap; i < n; i++) {
                uint16_t key = a[i];
                uint16_t j = i;
                while (j >= gap && a[j - gap] > key) {
                    a[j] = a[j - gap];
                    j -= gap;
                }
                a[j] = key;
            }
        }
    }
    static uint16_t med3(uint16_t x, uint16_t y, uint16_t z) {
        if (x > y) { uint16_t t = x; x = y; y = t; }
        if (y > z) { uint16_t t = y; y = z; z = t; }
        if (x > y) { uint16_t t = x; x = y; y = t; }
        return y;
    }
    static bool wh(const LineRead &l, int i) { return l.color[i] == COLOR_WHITE; }

    void setStatus(const char *s) { strncpy(info.status, s, sizeof(info.status) - 1); info.status[sizeof(info.status) - 1] = 0; }
    void pump()    { if (tick && millis() - _lastTick >= tickMs) { _lastTick = millis(); tick(); } }
    void pumpNow() { if (tick) { _lastTick = millis(); tick(); } }
    void syncInfo(){ info.hdg = _hdg; info.retreat = _retreat; info.px = _px; info.py = _py; info.nJ = _nJ; info.sp = _sp; }

    void logf(const char *fmt, ...) {
        char *dst = info.log[info.logSeq % DR_LOG_N];
        va_list a; va_start(a, fmt); vsnprintf(dst, DR_LOG_W, fmt, a); va_end(a);
        info.logSeq++;
        Serial.println(dst);
    }

    bool stopped() { _m.brake(); info.state = DR_ESTOP; setStatus("EMERGENCY STOP"); logf("Emergency stop"); pumpNow(); return false; }
    bool halted()  { return _c.abort ? stopped() : false; }
    bool fail(const char *m) { _m.brake(); info.state = DR_ERROR; setStatus(m); logf("ERROR: %s", m); pumpNow(); return false; }
    bool finish(DryState s, const char *m) {
        _m.brake(); info.state = s; setStatus(m); syncInfo();
        if (s == DR_DONE && ledPin >= 0) digitalWrite(ledPin, HIGH);
        pumpNow();
        return s == DR_DONE;
    }

    static const char* dirWord(uint8_t rel) {
        static const char* W[4] = { "STRAIGHT", "RIGHT", "BACK", "LEFT" };
        return W[rel & 3];
    }

    static void relOpts(uint8_t m, uint8_t h, char *o) {
        uint8_t k = 0;
        if ((m >> ((h + 3) & 3)) & 1) o[k++] = 'L';
        if ((m >> h) & 1)             o[k++] = 'S';
        if ((m >> ((h + 1) & 3)) & 1) o[k++] = 'R';
        o[k] = 0;
    }

    static void formatSteps(const RouteStep *st, uint8_t len, char *out, size_t outSz) {
        size_t n = 0;
        out[0] = 0;
        for (uint8_t i = 0; i < len && n + 1 < outSz; i++) {
            int w = snprintf(out + n, outSz - n, "%s%c:%u", i ? "," : "", st[i].move, (unsigned)st[i].distMm);
            if (w <= 0) break;
            if ((size_t)w >= outSz - n) { n = outSz - 1; break; }
            n += (size_t)w;
        }
        out[n] = 0;
    }

    void parseRouteString(const char *r) {
        _routeLen = 0;
        if (!r || !r[0]) return;
        const char *q = r;
        while (*q && _routeLen < DR_MAX_STEPS) {
            while (*q == ' ' || *q == ',') q++;
            if (!*q) break;
            char mv = *q;
            if (mv != 'L' && mv != 'R' && mv != 'S' && mv != 'B') { q++; continue; }
            q++;
            uint16_t dist = 0;
            if (*q == ':') {
                q++;
                unsigned long val = 0;
                while (*q >= '0' && *q <= '9') { val = val * 10UL + (unsigned long)(*q - '0'); q++; }
                dist = (uint16_t)min(val, 60000UL);
            }
            _routeSteps[_routeLen++] = { mv, dist };
        }
    }

    void appendStep(char mv, uint16_t distMm) {
        if (_nSteps < DR_MAX_STEPS) {
            _steps[_nSteps++] = { mv, distMm };
        }
    }

    void saveWinningRoute() {
        rebuild();
        _routeLen = _nSteps;
        for (uint8_t i = 0; i < _routeLen; i++) _routeSteps[i] = _steps[i];
        formatSteps(_routeSteps, _routeLen, _route, sizeof(_route));
        _routeValid = true;
        strncpy(info.route, _route, sizeof(info.route) - 1);
        info.route[sizeof(info.route) - 1] = 0;
        logf("Saved route (%u): %s", _routeLen, _route[0] ? _route : "(straight)");
    }

    void rebuild() {
        char *s = info.stack; size_t n = 0; s[0] = 0;
        for (uint8_t i = 0; i < _sp; i++) {
            Junction &J = _J[_st[i].j];
            char o[4]; relOpts(J.open & ~(1 << J.parentDir), J.arr, o);
            char t = '?';
            if (_st[i].took < 4) t = "SRBL"[(_st[i].took - J.arr) & 3];
            n += snprintf(s + n, sizeof(info.stack) - n, "#%u[%s>%c] ", _st[i].j, o, t);
            if (n >= sizeof(info.stack)) { n = sizeof(info.stack) - 1; break; }
        }
        formatSteps(_steps, _nSteps, info.path, sizeof(info.path));
        syncInfo();
    }

    void startSoftRamp() { _rampStartMs = millis(); }

    float rampFrac() const {
        if (DR_SOFT_START_MS <= 0 || _rampStartMs == 0) return 1.0f;
        uint32_t elapsed = millis() - _rampStartMs;
        if (elapsed >= (uint32_t)DR_SOFT_START_MS) return 1.0f;
        return (float)elapsed / (float)DR_SOFT_START_MS;
    }

    int rampedSpeed(int targetSpd) const {
        float frac = rampFrac();
        if (frac >= 1.0f) return targetSpd;
        int startPwm = min((int)DR_SOFT_START_MIN_PWM, targetSpd);
        return startPwm + (int)roundf((targetSpd - startPwm) * frac);
    }

    void pidStep(const LineRead &lr, float dt, float distMm) {
        int activeBase = _base;
        float kdScale = 1.0f;

        if (_justTurned && p.blankMm > 1.0f && distMm < p.blankMm) {
            float frac = constrain(distMm / p.blankMm, 0.0f, 1.0f);
            activeBase = _creep + (int)roundf((_base - _creep) * frac);
            kdScale = 0.6f + 0.4f * frac;
        }

        // Smooth soft-start from standstill (after swipe, turn, straight exit, or run start)
        float tFrac = rampFrac();
        if (tFrac < 1.0f) {
            activeBase = min(activeBase, rampedSpeed(activeBase));
            kdScale *= (0.5f + 0.5f * tFrac);
        }

        if (lr.hasWhite) {
            float err = lr.lineErr;
            if (_firstSample) {
                _lastErr = err;
                _firstSample = false;
            }
            _integ = constrain(_integ + err * dt, -2500.0f, 2500.0f);
            float d = (err - _lastErr) / max(dt / 0.004f, 0.25f);
            _dFilt = 0.65f * _dFilt + 0.35f * (p.kd * kdScale) * d;
            _lastErr = err;
            info.err = err; info.pTerm = p.kp * err; info.iTerm = p.ki * _integ; info.dTerm = _dFilt;
            _corr = info.pTerm + info.iTerm + info.dTerm;
        } else {
            // Last-error recovery: steer gently back toward the side the line exited instead of drifting straight
            if (!_firstSample && fabsf(_lastErr) > 350.0f) {
                float mag = min(fabsf(_lastErr) * p.kp * 0.85f, 45.0f);
                _corr = (_lastErr > 0.0f) ? mag : -mag;
            } else {
                _corr = 0.0f;
            }
            _firstSample = true;
        }

        int outCap = (tFrac < 1.0f) ? min(p.maxPwm, activeBase + 70) : p.maxPwm;
        _m.setMotors(constrain((int)roundf(activeBase + _corr), -outCap, outCap),
                     constrain((int)roundf(activeBase - _corr), -outCap, outCap));
    }

    void resetHold() {
        _yawInteg = 0.0f;
        _holdLastUs = micros();
    }

    void holdStep(float holdYaw, int spd) {
        _imu.update(true);
        uint32_t now = micros();
        float dt = (_holdLastUs > 0) ? ((now - _holdLastUs) * 1e-6f) : 0.002f;
        _holdLastUs = now;
        if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;
        float err = holdYaw - _imu.yawDeg;
        _yawInteg = constrain(_yawInteg + err * dt, -15.0f, 15.0f);
        float c = constrain(err * p.yawKp + _yawInteg * DR_YAW_HOLD_KI, -45.0f, 45.0f);
        _m.setMotors((int)roundf(spd + c), (int)roundf(spd - c));
    }

    // ---------- Dead-end confirmation: drive 10 cm further straight to check for a line ----------
    // Returns true if dead end is CONFIRMED (no line in 10 cm -> brake and U-turn in place, no reverse).
    // Returns false if a white line IS found within 10 cm (or aborted) so follow() can resume.
    bool verifyDeadEnd() {
        _imu.update();
        float holdYaw = _imu.yawDeg;
        float startD  = _e.getDistAvg();
        uint8_t nFollow = constrain(p.followSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);

        logf("Line lost -> checking %.0f mm ahead", (float)DR_DEAD_END_CHECK_MM);
        resetHold(); startSoftRamp();
        uint32_t t0 = millis();
        bool foundLine = false;

        while (!_c.abort && (millis() - t0 < (uint32_t)DR_DEAD_END_TIMEOUT_MS)) {
            LineRead lr = _c.detectLine(nFollow, false);
            float d = _e.getDistAvg(); info.segMm = d;
            pump();
            if (lr.hasWhite) {
                foundLine = true;
                break;
            }
            if (d - startD >= DR_DEAD_END_CHECK_MM) {
                break;
            }
            if (_c.abort) break;
            holdStep(holdYaw, rampedSpeed(_creep));
        }

        _m.brake();
        if (_c.abort) return false;
        if (foundLine) {
            logf("Line resumed at +%.0f mm -> continuing", max(0.0f, _e.getDistAvg() - startD));
            return false;
        }
        return true;
    }

    // ---------- follow line until a junction branch (30-sample rolling window) or dead end ----------
    Ev follow(float minJuncMm = -1.0f, uint8_t allowSideMask = 3, float passSMm = -1.0f) {
        _e.reset();
        _c.resetJuncWindow();
        _allWhiteStart = -1.0f; _allWhiteMiss = 0;
        _integ = _lastErr = _dFilt = _corr = 0;
        _firstSample = true;
        if (!_rollingStart) startSoftRamp(); else _rampStartMs = 0;
        _rollingStart = false;
        uint32_t last = micros();
        uint32_t stallMs = millis();
        float stallD = 0.0f;
        float lostStart = -1; uint8_t hit = 0;
        float juncGateMm = (minJuncMm >= 0.0f) ? minJuncMm : p.blankMm;
        _faultMsg[0] = 0;
        while (!_c.abort) {
            applyPending(); syncSpeeds();
            uint8_t nFollow = constrain(p.followSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
            float d = _e.getDistAvg(); info.segMm = d;
            bool checkJunc = (allowSideMask != 0) && (d >= juncGateMm);
            LineRead lr = _c.detectLine(nFollow, checkJunc);
            uint32_t now = micros(); float dt = (now - last) * 1e-6f; last = now;
            if (dt <= 0.0f) dt = 0.004f;
            else if (dt > 0.25f) dt = 0.25f;
            d = _e.getDistAvg(); info.segMm = d;
            pump();
            if (fabsf(d - stallD) >= DR_STALL_MIN_MM) { stallD = d; stallMs = millis(); }
            else if (millis() - stallMs >= (uint32_t)DR_STALL_TIMEOUT_MS) {
                _m.brake(); strcpy(_faultMsg, "ERR: Wheel stall in follow"); return EV_FAULT;
            }
            if (d >= DR_MAX_SEG_MM) {
                _m.brake(); strcpy(_faultMsg, "ERR: Segment runaway limit"); return EV_FAULT;
            }
            if (lr.whiteCount > DR_END_BOX_GT_WHITE) {
                _allWhiteMiss = 0;
                if (_allWhiteStart < 0.0f) _allWhiteStart = d;
                if (d - _allWhiteStart >= p.endBoxMm) { _m.brake(); return EV_END; }
            } else if (_allWhiteStart >= 0.0f) {
                if (++_allWhiteMiss >= DR_END_BOX_MISS_TOL) { _allWhiteStart = -1.0f; _allWhiteMiss = 0; }
            }
            if (d >= p.blankMm) {
                _justTurned = false;
                bool insideWhiteBox = (_allWhiteStart >= 0.0f) && ((d - _allWhiteStart) >= 45.0f);
                if (!insideWhiteBox && allowSideMask != 0 && d >= juncGateMm) {
                    static constexpr uint8_t MID4_MASK = 0x3C;  // S2, S3, S4, S5
                    uint8_t midWhite = (uint8_t)__builtin_popcount(lr.juncWhiteMask & MID4_MASK);
                    bool midOk = lr.juncReady && (midWhite >= JUNC_MID_MIN_WHITE);
                    bool L = ((allowSideMask & 1) != 0) && midOk && lr.juncL;
                    bool R = ((allowSideMask & 2) != 0) && midOk && lr.juncR;
                    if (L || R) {
                    if (hit == 0) { _trigL = L; _trigR = R; }
                    else          { _trigL |= L; _trigR |= R; }
                    if (++hit >= JUNC_TRIGGER_HITS) {
                        _d0 = d;
                        snapshotRollingWindow(_trigL && _trigR ? "JUNC LR" : (_trigL ? "JUNC L" : "JUNC R"), true);
                        return EV_JUNC;
                    }
                    } else {
                        hit = 0; _trigL = false; _trigR = false;
                    }
                } else {
                    hit = 0; _trigL = false; _trigR = false;
                }
                // Replay safety: if expecting a Straight ('S') split and we already rolled past its distance window
                // without triggering (and not on an END box), return EV_PASS_S to auto-sync to the next route step.
                if (passSMm > 0.0f && d >= passSMm && _allWhiteStart < 0.0f) {
                    return EV_PASS_S;
                }
                if (lr.whiteCount == 0) {
                    if (lostStart < 0) lostStart = d;
                    else if (d - lostStart >= p.deadEndMm) {
                        if (verifyDeadEnd()) { _m.brake(); return EV_LOST; }
                        if (_c.abort) break;
                        // Line resumed across gap/scuff: reset window & blank junctions briefly while re-centering
                        _c.resetJuncWindow();
                        juncGateMm = max(juncGateMm, _e.getDistAvg() + p.blankMm);
                        lostStart = -1;
                        hit = 0; _trigL = false; _trigR = false;
                        _integ = 0.0f; _firstSample = true; _dFilt = 0.0f; _corr = 0.0f;
                        startSoftRamp();
                        stallD = _e.getDistAvg(); stallMs = millis();
                        last = micros();
                        continue;
                    }
                } else lostStart = -1;
            }
            if (_c.abort) break;
            pidStep(lr, dt, d);
        }
        _m.brake();
        return EV_ABORT;
    }

    // Parameters are NOT mutated mid-crawl so decideMm and moveMm stay consistent.
    // L/R use the 67% S0/S7 + 33% S1/S6 confidence flags from detectLine(); Straight (S)
    // and END box detection continue working normally.
    int crawl(bool &L, bool &S, bool &R, bool fastStraight = false) {
        L = _trigL; R = _trigR; S = false;
        _imu.update(true);
        float hold   = _imu.yawDeg;
        float allStart = _allWhiteStart;
        uint8_t allMiss = _allWhiteMiss;
        float decide = min(p.decideMm, p.moveMm);
        float move   = max(p.moveMm, decide);
        uint8_t nJunc = constrain(p.juncSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
        bool decided = false;
        int  crawlSpd = fastStraight ? _base : _creep;
        resetHold();
        uint32_t crawlT0 = millis(), stallMs = crawlT0;
        float stallD = _e.getDistAvg();
        _faultMsg[0] = 0;
        while (!_c.abort) {
            float d = _e.getDistAvg(); info.segMm = d;
            LineRead lr = _c.detectLine(nJunc, d <= _d0 + JUNC_CRAWL_LR_MM);
            d = _e.getDistAvg(); info.segMm = d;
            pump();
            if (fabsf(d - stallD) >= DR_STALL_MIN_MM) { stallD = d; stallMs = millis(); }
            else if (millis() - stallMs >= (uint32_t)DR_STALL_TIMEOUT_MS) {
                _m.brake(); strcpy(_faultMsg, "ERR: Wheel stall in crawl"); return 4;
            }
            if (millis() - crawlT0 >= (uint32_t)DR_CRAWL_TIMEOUT_MS) {
                _m.brake(); strcpy(_faultMsg, "ERR: Crawl timeout"); return 4;
            }
            if (d <= _d0 + JUNC_CRAWL_LR_MM) {
                L |= lr.juncL;
                R |= lr.juncR;
            }
            if (lr.whiteCount > DR_END_BOX_GT_WHITE) {
                allMiss = 0;
                if (allStart < 0.0f) allStart = d;
                if (d - allStart >= p.endBoxMm) { _m.brake(); return 1; }
            } else if (allStart >= 0.0f) {
                if (++allMiss >= DR_END_BOX_MISS_TOL) { allStart = -1.0f; allMiss = 0; }
            }
            if (d >= _d0 + decide) {
                S |= wh(lr, 3) || wh(lr, 4);
                decided = true;
            }
            // Independent END-box guard: never exit crawl as a junction while still on all-white
            if (decided && d >= _d0 + move && allStart < 0.0f) {
                if (!fastStraight) _m.brake();
                return 0;
            }
            if (_c.abort) break;
            holdStep(hold, crawlSpd);
        }
        _m.brake();
        return 2;
    }

    enum TurnRes : uint8_t { TURN_OK, TURN_NO_LINE, TURN_FAIL };

    // Execute turn to `dir`.
    //  - For 90 deg Left (r==3) or Right (r==1): checks if a real white line exists after turning;
    //    if not found (fake turn) and allowRevert==true, reverts cleanly back to the line where it was
    //    (snapping onto the straight line if hasOrigLine==true, else exact 0 deg) and returns TURN_NO_LINE.
    //  - For 180 deg turns (r==2): unchanged standard 180 deg turn (no fake-turn check or revert).
    TurnRes tryTurnTo(uint8_t dir, bool allowRevert = true, bool hasOrigLine = false) {
        int r = (dir - _hdg) & 3;
        if (r != 0) {
            if (_c.abort) return TURN_FAIL;
            _m.brake(); delay(20);
            if (_c.abort) return TURN_FAIL;
            bool ok;
            uint8_t prevTakeover = _c.takeoverSamples;
            _c.takeoverSamples = constrain(p.takeoverSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
            if (r == 1)      ok = _c.turn90ToLine(TURN_RIGHT, min(p.turnStartDeg, 88.0f), p.turnSpeed);
            else if (r == 3) ok = _c.turn90ToLine(TURN_LEFT,  min(p.turnStartDeg, 88.0f), p.turnSpeed);
            else             ok = _c.turnToLine(TURN_RIGHT, 180.0f, min(p.uTurnStartDeg, 175.0f), p.turnSpeed);
            _c.takeoverSamples = prevTakeover;
            if (_c.abort) return TURN_FAIL;
            if (!ok) {
                if (allowRevert && (r == 1 || r == 3)) {
                    float turnedDeg = _imu.yawDeg;
                    logf("Fake %s (no line) -> reverting %.0f deg", (r == 1) ? "RIGHT" : "LEFT", fabsf(turnedDeg));
                    _m.brake(); delay(15);
                    if (_c.abort) return TURN_FAIL;
                    _c.revertTurnToLine(turnedDeg, hasOrigLine, p.turnSpeed);
                    _m.brake(); delay(10);
                    if (_c.abort) return TURN_FAIL;
                    return TURN_NO_LINE;
                }
                fail("Turn failed: new line not found");
                return TURN_FAIL;
            }
            _m.brake(); delay(5);
            if (_c.abort) return TURN_FAIL;
            _e.reset();
            _justTurned = true;
        }
        _hdg = dir; syncInfo();
        return TURN_OK;
    }

    bool turnTo(uint8_t dir) {
        return tryTurnTo(dir, false) == TURN_OK;
    }

    // Pure IMU 180 deg U-turn after 10 cm dead-end forward check (no reversing),
    // then drive forward straight back onto the white line so follow() can resume cleanly.
    bool deadEndUTurn() {
        if (_c.abort) return false;
        _m.brake(); delay(20);
        if (_c.abort) return false;

        if (!_c.turnIMU(TURN_RIGHT, 180.0f, p.turnSpeed)) {
            if (_c.abort) return false;
            return fail("Dead-end 180 turn failed");
        }
        _m.brake(); delay(5);
        if (_c.abort) return false;
        _e.reset();
        _carryMm = 0.0f;

        _hdg = (_hdg + 2) & 3;
        _justTurned = true;
        syncInfo();

        // Drive forward straight until the white line is under the sensor bar again
        _imu.update();
        float holdYaw = _imu.yawDeg;
        float startD  = _e.getDistAvg();
        float maxBack = DR_DEAD_END_CHECK_MM + p.deadEndMm + 80.0f;
        uint8_t nFollow = constrain(p.followSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES);
        resetHold();
        startSoftRamp();
        uint32_t t0 = millis();
        while (!_c.abort && (millis() - t0 < (uint32_t)DR_DEAD_END_TIMEOUT_MS)) {
            LineRead lr = _c.detectLine(nFollow, false);
            pump();
            if (lr.hasWhite) {
                return true;
            }
            if (_e.getDistAvg() - startD >= maxBack) {
                break;
            }
            if (_c.abort) break;
            holdStep(holdYaw, rampedSpeed(_creep));
        }
        _m.brake();
        if (_c.abort) return false;
        return fail("Dead-end U-turn: line not reacquired");
    }

    // LSRB priority: Left (+3) -> Straight (+0) -> Right (+1); Back handled on exhaustion
    int pick(uint8_t m) {
        const uint8_t o[3] = { 3, 0, 1 };
        for (uint8_t k = 0; k < 3; k++) { int d = (_hdg + o[k]) & 3; if ((m >> d) & 1) return d; }
        return -1;
    }

    int findJ(int x, int y, uint8_t back) {
        int best = -1; float bd = p.matchTolMm + 1, near = 1e9f; int nearId = -1;
        for (uint8_t i = 0; i < _nJ; i++) {
            if (!((_J[i].open >> back) & 1)) continue;
            float d = abs(_J[i].x - x) + abs(_J[i].y - y);
            if (d < near) { near = d; nearId = i; }
            if (d < bd) { bd = d; best = i; }
        }
        if (best >= 0) logf("Matched existing Node #%d (%.0f mm away)", best, bd);
        return best;
    }

    bool node(float seg, uint16_t detMm, bool L, bool S, bool R) {
        static const int8_t DX[4] = { 0, 1, 0, -1 }, DY[4] = { -1, 0, 1, 0 };
        uint8_t back = (_hdg + 2) & 3;
        if (!_retreat) { _px += DX[_hdg] * (int)seg; _py += DY[_hdg] * (int)seg; }

        int  j = -1;
        bool createdNew = false;

        for (uint8_t attempt = 0; attempt < 4; attempt++) {
            uint8_t seen = (L ? 1 << ((_hdg + 3) & 3) : 0) | (S ? 1 << _hdg : 0) | (R ? 1 << ((_hdg + 1) & 3) : 0);
            int n = (int)L + (int)S + (int)R;

            if (j < 0) {
                if (n == 0) {
                    logf("No exits -> U-turn");
                    _retreat = true; _carryMm = 0.0f; syncInfo();
                    return turnTo(back);
                }
                if (n == 1) {
                    int d = 0; while (!((seen >> d) & 1)) d++;
                    char o[4]; relOpts(seen, _hdg, o);
                    logf("Corner %s (det %u mm, seg %.0f mm)", o, (unsigned)detMm, seg);
                    syncInfo();
                    uint8_t prevHdg = _hdg;
                    TurnRes tr = tryTurnTo((uint8_t)d, true, true);
                    if (tr == TURN_OK) {
                        if (d == prevHdg) {
                            // False L/R reverted leaving only Straight: carry distance forward without storing a turn
                            _carryMm += seg;
                        } else {
                            if (!_retreat) {
                                appendStep((d == ((prevHdg + 3) & 3)) ? 'L' : 'R', detMm);
                                rebuild();
                            }
                            _carryMm = 0.0f;
                        }
                        return true;
                    }
                    if (tr == TURN_NO_LINE) {
                        // False L/R corner reverted back to 0 deg: remove from detection & check if straight line exists
                        if (d == ((_hdg + 3) & 3)) L = false;
                        else if (d == ((_hdg + 1) & 3)) R = false;
                        LineRead chk = _c.detectLine(constrain(p.takeoverSamples, (uint8_t)1, (uint8_t)CTRL_MAX_SAMPLES), false);
                        if (_c.isValidTurn90Line(chk)) S = true;
                        logf("Removed false %s from detection%s", o, S ? " -> resuming Straight" : "");
                        continue;
                    }
                    return false;
                }

                char o[4]; relOpts(seen, _hdg, o);
                if (_retreat && _sp > 0) {
                    j = _st[_sp - 1].j; _px = _J[j].x; _py = _J[j].y;
                    // Erase all corners & splits recorded along the failed branch after Node j
                    _nSteps = _st[_sp - 1].stepIdx;
                    _carryMm = 0.0f;
                    logf("Backtracked to Node #%d (exits: %s)", j, o);
                } else {
                    j = findJ(_px, _py, back);
                    if (j >= 0) {
                        _J[j].tried |= 1 << back;
                        logf("Loop hit Node #%d -> U-turn", j);
                        snprintf(info.junc, sizeof(info.junc), "#%d known (loop) | pos %d,%d", j, _px, _py);
                        _retreat = true; _carryMm = 0.0f; syncInfo();
                        return turnTo(back);
                    }
                    if (_nJ >= DR_MAX_J) return fail("Junction memory full");
                    j = _nJ++;
                    createdNew = true;
                    _J[j] = { (int16_t)_px, (int16_t)_py, (uint8_t)(seen | (1 << back)), (uint8_t)(1 << back), back, _hdg };
                    _st[_sp++] = { (uint8_t)j, 255, _nSteps, detMm };
                    logf("New %s Node #%d (exits: %s, det %u mm)", n == 3 ? "+" : "T", j, o, (unsigned)detMm);
                    snprintf(info.junc, sizeof(info.junc), "#%d %s opts=%s | det %umm | pos %d,%d", j, n == 3 ? "+" : "T", o, (unsigned)detMm, _px, _py);
                }
            }

            uint8_t untried = _J[j].open & ~_J[j].tried;
            int dir = pick(untried);
            if (dir >= 0) {
                uint8_t prevTried   = _J[j].tried;
                uint8_t prevTook    = _st[_sp - 1].took;
                bool    prevRetreat = _retreat;
                _J[j].tried |= 1 << dir;
                _st[_sp - 1].took = (uint8_t)dir;
                _retreat = false;
                logf("Node #%d -> go %s", j, dirWord((dir - _hdg) & 3));

                uint8_t prevHdg = _hdg;
                bool hasStraightAhead = S || ((_J[j].open >> _hdg) & 1);
                TurnRes tr = tryTurnTo((uint8_t)dir, true, hasStraightAhead);
                if (tr == TURN_OK) {
                    char mv = "SRBL"[(dir - _J[j].arr) & 3];
                    _nSteps = _st[_sp - 1].stepIdx;
                    appendStep(mv, _st[_sp - 1].arrDistMm);
                    _carryMm = 0.0f;
                    if (((dir - prevHdg) & 3) == 0) _e.reset();
                    rebuild();
                    return true;
                }
                if (tr == TURN_NO_LINE) {
                    // Revert completed: remove false L/R branch from detection and node exits
                    uint8_t bit = (uint8_t)(1U << dir);
                    _J[j].open  &= (uint8_t)~bit;
                    _J[j].tried  = (uint8_t)(prevTried & ~bit);
                    _st[_sp - 1].took = prevTook;
                    _retreat = prevRetreat;
                    if (dir == ((_hdg + 3) & 3)) L = false;
                    else if (dir == ((_hdg + 1) & 3)) R = false;
                    logf("Removed false %s from Node #%d", dirWord((dir - _hdg) & 3), j);

                    // If this node was just created and now has <= 1 forward exit, undo the false node
                    uint8_t fwdOpen = (uint8_t)(_J[j].open & ~(1U << back));
                    if (createdNew && __builtin_popcount(fwdOpen) <= 1) {
                        _nSteps = _st[_sp - 1].stepIdx;
                        _sp--;
                        _nJ--;
                        j = -1;
                        createdNew = false;
                        logf("False split undone -> continuing");
                    }
                    rebuild();
                    continue;
                }
                return false;
            }
            if (_sp <= 1) { rebuild(); logf("Maze fully explored, no goal found"); return finish(DR_EXHAUSTED, "Explored everything - END not found"); }
            uint8_t pd = _J[j].parentDir;
            _nSteps = _st[_sp - 1].stepIdx;
            _sp--; _retreat = true; _carryMm = 0.0f;
            logf("Node #%d done -> backtracking", j);
            rebuild();
            return turnTo(pd);
        }
        return fail("Junction recovery failed");
    }
};
