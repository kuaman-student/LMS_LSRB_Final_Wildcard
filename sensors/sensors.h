// ================== sensors.h — 8-Channel QTRX-RC Reflectance Array ==================
// Direct ESP32 GPIO bank-0 register I/O + configurable QTRX_TIMEOUT_US discharge window
// + Median-of-3 spike rejection + 1/t Conductance normalization (0 = white, 1000 = black).
#pragma once
#include <Arduino.h>
#include <math.h>
#include <new>
#if defined(ESP32)
  #include <soc/gpio_reg.h>
#endif

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

class Sensors {
public:
    static constexpr const uint8_t* PINS = IR_PINS;

    uint16_t raw[IR_SENSOR_COUNT]    = {0};
    uint16_t calVal[IR_SENSOR_COUNT] = {0};
    uint16_t calMin[IR_SENSOR_COUNT];
    uint16_t calMax[IR_SENSOR_COUNT];
    uint16_t activeTimeoutUs = QTRX_FAST_TIMEOUT_US; // Runtime cutoff (calibration always uses QTRX_TIMEOUT_US)

    Sensors() {
        resetCalibration();
    }

    void begin() {
        _pinMask = 0;
        _fastBank0 = true;
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            // IMPORTANT on ESP32: call OUTPUT first so GPIO_FUNCn_OUT_SEL_CFG routes SIG_GPIO_OUT_IDX
            // (especially for JTAG/strapping pins GPIO 13 & 15), then INPUT so FUN_IE=1 (input buffer on).
            pinMode(IR_PINS[i], OUTPUT);
            digitalWrite(IR_PINS[i], HIGH);
            pinMode(IR_PINS[i], INPUT);
            if (IR_PINS[i] < 32) {
                _pinBit[i] = (1UL << IR_PINS[i]);
                _pinMask  |= _pinBit[i];
            } else {
                _fastBank0 = false;
                _pinBit[i] = 0;
            }
        }
    }

    void resetCalibration() {
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            calMin[i] = QTRX_TIMEOUT_US;
            calMax[i] = 0;
        }
    }

    bool isChannelCalibrated(uint8_t i) const {
        return (i < IR_SENSOR_COUNT) && (calMax[i] > calMin[i] + IR_MIN_CAL_SPREAD_US);
    }

    bool isCalibrated() const {
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            if (!isChannelCalibrated(i)) return false;
        }
        return true;
    }

    const uint16_t* readRaw(uint16_t* out = nullptr, uint16_t timeoutUs = 0) {
        uint16_t to = (timeoutUs > 0) ? timeoutUs : activeTimeoutUs;
        readRawOnce(raw, to);
        if (out) {
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) out[i] = raw[i];
        }
        return raw;
    }

    // Sweep calibration using full QTRX_TIMEOUT_US + Median-of-3 spike rejection,
    // sorting per channel and discarding 5% lowest + 5% highest (10% total) before setting calMin/calMax.
    void calibrate(uint32_t durationMs) {
        uint16_t a[IR_SENSOR_COUNT], b[IR_SENSOR_COUNT], c[IR_SENSOR_COUNT];
        uint16_t cap = DR_CAL_MAX_SAMPLES;
        uint16_t* hist = new (std::nothrow) uint16_t[(size_t)IR_SENSOR_COUNT * cap];
        if (!hist) { cap = 256; hist = new (std::nothrow) uint16_t[(size_t)IR_SENSOR_COUNT * cap]; }
        auto H = [&](uint8_t ch, uint16_t idx) -> uint16_t& { return hist[(size_t)ch * cap + idx]; };
        uint16_t cnt = 0;
        uint16_t stride = 1, seen = 0;
        uint32_t t0 = millis();
        while (millis() - t0 < durationMs) {
            readRawOnce(a, QTRX_TIMEOUT_US);
            readRawOnce(b, QTRX_TIMEOUT_US);
            readRawOnce(c, QTRX_TIMEOUT_US);
            bool take = ((seen++ % stride) == 0);
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                uint16_t m = median3(a[i], b[i], c[i]);
                raw[i] = m;
                if (hist) {
                    if (take && cnt < cap) H(i, cnt) = m;
                } else {
                    if (m < calMin[i]) calMin[i] = m;
                    if (m > calMax[i]) calMax[i] = m;
                }
            }
            if (hist && take) {
                cnt++;
                if (cnt >= cap) {
                    uint16_t half = cnt / 2;
                    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                        for (uint16_t k = 0; k < half; k++) H(i, k) = H(i, (uint16_t)(k * 2));
                    }
                    cnt = half;
                    stride = (uint16_t)min((int)stride * 2, 64);
                }
            }
            yield();
        }
        if (hist && cnt > 0) {
            uint16_t trim = (cnt >= 20) ? (uint16_t)((cnt * DR_CAL_TRIM_PCT) / 100U)
                                        : ((cnt >= 3) ? 1 : 0);
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                sortU16(&hist[(size_t)i * cap], cnt);
                calMin[i] = H(i, trim);
                calMax[i] = H(i, (uint16_t)(cnt - 1 - trim));
            }
        }
        delete[] hist;
        Serial.print("calMin: ");
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { Serial.print(calMin[i]); Serial.print(' '); }
        Serial.print("| calMax: ");
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { Serial.print(calMax[i]); Serial.print(' '); }
        Serial.println();
    }

    // Fast integer Hyperbolic 1/t conductance normalization (0 = white at calMin, 1000 = black at calMax).
    // Uses activeTimeoutUs for max scan rate; any channel still HIGH at activeTimeoutUs clamps cleanly to 1000 (black).
    const uint16_t* readCalibrated(uint16_t* out = nullptr) {
        uint16_t to = constrain(activeTimeoutUs, (uint16_t)400, (uint16_t)QTRX_TIMEOUT_US);
        readRawOnce(raw, to);
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            uint16_t lo = (calMin[i] == 0) ? 1 : calMin[i];
            uint16_t hi = calMax[i];
            if (hi <= lo + IR_NORM_MIN_SPREAD_US) {
                calVal[i] = 1000;
            } else {
                uint16_t v = raw[i];
                if (v <= lo) {
                    calVal[i] = 0;
                } else if (v >= hi || v >= to) {
                    calVal[i] = 1000;
                } else {
                    uint32_t num = (uint32_t)(v - lo) * (uint32_t)hi * 1000UL;
                    uint32_t den = (uint32_t)v * (uint32_t)(hi - lo);
                    uint32_t n   = (num + (den >> 1)) / den;
                    calVal[i]    = (n > 1000UL) ? 1000 : (uint16_t)n;
                }
            }
            if (out) out[i] = calVal[i];
        }
        return calVal;
    }

private:
    uint32_t _pinMask = 0;
    uint32_t _pinBit[IR_SENSOR_COUNT] = {0};
#if defined(ESP32)
    portMUX_TYPE _rcMux = portMUX_INITIALIZER_UNLOCKED;
#endif
    bool     _fastBank0 = false;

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

    static uint16_t median3(uint16_t x, uint16_t y, uint16_t z) {
        if (x > y) { uint16_t t = x; x = y; y = t; }
        if (y > z) { uint16_t t = y; y = z; z = t; }
        if (x > y) { uint16_t t = x; x = y; y = t; }
        return y;
    }

    void readRawOnce(uint16_t dst[IR_SENSOR_COUNT], uint16_t timeoutUs) {
        if (timeoutUs < 200) timeoutUs = 200;
#if defined(ESP32)
        if (_fastBank0 && _pinMask != 0) {
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) dst[i] = timeoutUs;

            // Guard the 10 us charge + release pulse against FreeRTOS/Wi-Fi ISR jitter
            portENTER_CRITICAL(&_rcMux);
            REG_WRITE(GPIO_OUT_W1TS_REG, _pinMask);
            REG_WRITE(GPIO_ENABLE_W1TS_REG, _pinMask);
            delayMicroseconds(QTRX_CHARGE_US);
            REG_WRITE(GPIO_ENABLE_W1TC_REG, _pinMask);
            uint32_t tStart = micros();
            portEXIT_CRITICAL(&_rcMux);
            uint32_t pending = _pinMask;

            while (pending) {
                uint32_t elapsed = micros() - tStart;
                if (elapsed >= timeoutUs) break;
                uint32_t fallen = pending & ~REG_READ(GPIO_IN_REG);
                if (fallen) {
                    uint16_t tNow = (uint16_t)elapsed;
                    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                        if (fallen & _pinBit[i]) dst[i] = tNow;
                    }
                    pending &= ~fallen;
                }
            }
            return;
        }
#endif
        // Portable fallback if any pin >= 32 or non-ESP32 target
        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            pinMode(IR_PINS[i], OUTPUT);
            digitalWrite(IR_PINS[i], HIGH);
            dst[i] = timeoutUs;
        }
        delayMicroseconds(QTRX_CHARGE_US);

        uint32_t tStart = micros();
        uint8_t  doneMask = 0;
        const uint8_t fullMask = (uint8_t)((1U << IR_SENSOR_COUNT) - 1U);

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            pinMode(IR_PINS[i], INPUT);
        }

        while (doneMask != fullMask) {
            uint32_t elapsed = micros() - tStart;
            if (elapsed >= timeoutUs) break;
            uint16_t tNow = (uint16_t)elapsed;
            for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
                uint8_t bit = (uint8_t)(1U << i);
                if (!(doneMask & bit) && digitalRead(IR_PINS[i]) == LOW) {
                    dst[i] = tNow;
                    doneMask |= bit;
                }
            }
        }
    }
};
