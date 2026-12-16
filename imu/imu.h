// ================== imu.h — Basic LSM6DSO Gyro Yaw Driver ==================
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

class IMU {
public:
    bool    found      = false;
    bool    calibrated = false;
    uint8_t addr       = IMU_I2C_ADDR;
    uint8_t whoAmI     = 0;

    float   yawDeg     = 0.0f;   // Integrated heading in degrees
    float   gyroZ      = 0.0f;   // Current angular rate in deg/s
    float   gyroBias   = 0.0f;   // Zero-rate offset in raw LSB
    int     lastSpread = 0;      // Max - Min raw LSB during calibration

    // Probe I2C (0x6B then 0x6A) and configure LSM6DSO gyro: 416 Hz, 1000 dps
    bool begin() {
        Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
        Wire.setClock(IMU_I2C_INIT_FREQ);   // Slow clock for reliable initial probe
        delay(20);

        const uint8_t addrs[2] = {
            IMU_I2C_ADDR,
            (uint8_t)(IMU_I2C_ADDR == 0x6B ? 0x6A : 0x6B)
        };

        found = false;
        for (uint8_t a : addrs) {
            addr   = a;
            whoAmI = readReg(0x0F);  // WHO_AM_I
            // LSM6DS3=0x69, DSL/DS3TR-C=0x6A, DSR=0x6B, DSO/DSOX=0x6C, DSV=0x70
            if (whoAmI == 0x69 || whoAmI == 0x6A || whoAmI == 0x6B ||
                whoAmI == 0x6C || whoAmI == 0x70) {
                found = true;
                break;
            }
        }
        if (!found) return false;

        writeReg(0x12, 0x01);  // CTRL3_C: software reset
        delay(50);
        writeReg(0x12, 0x44);  // CTRL3_C: BDU=1, IF_INC=1
        writeReg(0x10, 0x00);  // CTRL1_XL: accelerometer power-down
        writeReg(0x11, 0x68);  // CTRL2_G: 416 Hz ODR, 1000 dps FS (35 mdps/LSB)
        delay(80);

        Wire.setClock(IMU_I2C_FREQ);
        _lastUs = micros();
        return true;
    }

    // Measure zero-rate bias (keep robot completely STILL) and zero yaw
    bool calibrate(int samples = IMU_CAL_SAMPLES) {
        if (!found) return false;
        delay(IMU_CAL_SETTLE_MS);  // Let chassis settle

        // Discard initial samples
        int discarded = 0;
        uint32_t t0 = millis();
        while (discarded < IMU_CAL_DISCARD && millis() - t0 < 500) {
            if (readReg(0x1E) & 0x02) {
                int16_t dummy = 0;
                if (readGyroZRaw(dummy)) discarded++;
            }
            yield();
        }

        int64_t sum = 0;
        int16_t mn = 32767, mx = -32768;
        int count = 0;
        t0 = millis();
        while (count < samples && millis() - t0 < 3000) {
            if (readReg(0x1E) & 0x02) {
                int16_t raw = 0;
                if (readGyroZRaw(raw)) {
                    sum += raw;
                    if (raw < mn) mn = raw;
                    if (raw > mx) mx = raw;
                    count++;
                }
            }
            yield();
        }

        if (count < 50) return false;

        gyroBias   = (float)sum / (float)count;
        lastSpread = (int)(mx - mn);
        yawDeg     = 0.0f;
        gyroZ      = 0.0f;
        _prevGyroZ = 0.0f;
        calibrated = true;
        _lastUs    = micros();
        return true;
    }

    // Call as frequently as possible inside loop() and turn loops.
    // fastPoll=false (IR line follow): 1200 us throttle to minimize I2C overhead.
    // fastPoll=true  (blocking turns/cal): 300 us throttle so every 416 Hz (2404 us) sample is caught cleanly.
    void update(bool fastPoll = false) {
        if (!found) return;
        uint32_t pollNow = micros();
        uint32_t minGap = fastPoll ? 300UL : 1200UL;
        if ((uint32_t)(pollNow - _lastPollUs) < minGap) return;
        _lastPollUs = pollNow;
        if ((readReg(0x1E) & 0x02) == 0) return;  // GDA bit: no new gyro sample yet

        int16_t raw = 0;
        if (!readGyroZRaw(raw)) return;

        uint32_t now = micros();
        float dt = (now - _lastUs) * 1e-6f;
        _lastUs = now;
        if (dt <= 0.0f || dt > IMU_MAX_DT_S) return;     // Ignore stale dt after pauses

        float bias = calibrated ? gyroBias : 0.0f;
        float gz   = (raw - bias) * IMU_GYRO_SENS_DPS * YAW_SIGN;
        if (calibrated && fabsf(gz) < IMU_GYRO_DEADBAND_DPS) gz = 0.0f;

        yawDeg    += 0.5f * (_prevGyroZ + gz) * dt;      // Trapezoidal integration
        _prevGyroZ = gz;
        gyroZ      = gz;
    }

    // Reset heading to 0 without recalibrating bias (flushes any stale unread gyro sample)
    void zeroYaw() {
        if (found && (readReg(0x1E) & 0x02)) {
            int16_t dummy = 0;
            readGyroZRaw(dummy);
        }
        yawDeg      = 0.0f;
        gyroZ       = 0.0f;
        _prevGyroZ  = 0.0f;
        _lastUs     = micros();
        _lastPollUs = 0;
    }

private:
    float    _prevGyroZ = 0.0f;
    uint32_t _lastUs    = 0;
    uint32_t _lastPollUs = 0;

    void writeReg(uint8_t reg, uint8_t val) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.write(val);
        Wire.endTransmission();
    }

    uint8_t readReg(uint8_t reg) {
        Wire.beginTransmission(addr);
        Wire.write(reg);
        Wire.endTransmission(false);
        if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0;
        return Wire.read();
    }

    bool readGyroZRaw(int16_t &out) {
        Wire.beginTransmission(addr);
        Wire.write(0x26);  // OUTZ_L_G
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
        uint8_t lo = Wire.read();
        uint8_t hi = Wire.read();
        out = (int16_t)((hi << 8) | lo);
        return true;
    }
};
