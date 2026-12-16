// ================== encoder.h — Native ESP32 Quadrature Encoders (mm) ==================
#pragma once
#include <Arduino.h>
#include <soc/gpio_reg.h>

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

static_assert(PIN_ENC_L_A >= 32 && PIN_ENC_L_B >= 32 &&
              PIN_ENC_R_A >= 32 && PIN_ENC_R_B >= 32,
              "Encoder pins in config.h must be GPIO 32..39 to use GPIO_IN1_REG");

// Quadrature lookup table (in DRAM so ISRs stay IRAM-safe)
DRAM_ATTR static const int8_t _ENC_QEM[16] = {
    0,  1, -1,  0,
   -1,  0,  0,  1,
    1,  0,  0, -1,
    0, -1,  1,  0
};

static volatile int32_t _encRawL  = 0;
static volatile int32_t _encRawR  = 0;
static volatile uint8_t _encPrevL = 0;
static volatile uint8_t _encPrevR = 0;
static portMUX_TYPE     _encMux   = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR _isrEncL() {
    uint32_t in = REG_READ(GPIO_IN1_REG);
    uint8_t cur = (((in >> (PIN_ENC_L_A - 32)) & 1) << 1) | ((in >> (PIN_ENC_L_B - 32)) & 1);
    _encRawL += _ENC_QEM[(_encPrevL << 2) | cur];
    _encPrevL = cur;
}

static void IRAM_ATTR _isrEncR() {
    uint32_t in = REG_READ(GPIO_IN1_REG);
    uint8_t cur = (((in >> (PIN_ENC_R_A - 32)) & 1) << 1) | ((in >> (PIN_ENC_R_B - 32)) & 1);
    _encRawR += _ENC_QEM[(_encPrevR << 2) | cur];
    _encPrevR = cur;
}

class Encoders {
public:
    // GPIO 34-39 are input-only with no internal pull-ups (external pull-ups required)
    void begin() {
        pinMode(PIN_ENC_L_A, INPUT);
        pinMode(PIN_ENC_L_B, INPUT);
        pinMode(PIN_ENC_R_A, INPUT);
        pinMode(PIN_ENC_R_B, INPUT);

        uint32_t in = REG_READ(GPIO_IN1_REG);
        _encPrevL = (((in >> (PIN_ENC_L_A - 32)) & 1) << 1) | ((in >> (PIN_ENC_L_B - 32)) & 1);
        _encPrevR = (((in >> (PIN_ENC_R_A - 32)) & 1) << 1) | ((in >> (PIN_ENC_R_B - 32)) & 1);

        reset();

        attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), _isrEncL, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_B), _isrEncL, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), _isrEncR, CHANGE);
        attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_B), _isrEncR, CHANGE);
    }

    // Zero both encoder counts
    void reset() {
        portENTER_CRITICAL(&_encMux);
        _encRawL = 0;
        _encRawR = 0;
        portEXIT_CRITICAL(&_encMux);
    }

    // Atomic tick snapshot (with ENC_L_DIR / ENC_R_DIR applied)
    void getTicks(int32_t &left, int32_t &right) const {
        portENTER_CRITICAL(&_encMux);
        left  = _encRawL * ENC_L_DIR;
        right = _encRawR * ENC_R_DIR;
        portEXIT_CRITICAL(&_encMux);
    }

    int32_t getTicksL() const { int32_t l, r; getTicks(l, r); return l; }
    int32_t getTicksR() const { int32_t l, r; getTicks(l, r); return r; }

    // Distances in millimeters
    void getDistMM(float &dL, float &dR, float &dAvg) const {
        int32_t l, r;
        getTicks(l, r);
        dL   = (float)l / TICKS_PER_MM;
        dR   = (float)r / TICKS_PER_MM;
        dAvg = 0.5f * (dL + dR);
    }

    float getDistL()   const { return (float)getTicksL() / TICKS_PER_MM; }
    float getDistR()   const { return (float)getTicksR() / TICKS_PER_MM; }
    float getDistAvg() const { float l, r, a; getDistMM(l, r, a); return a; }
};
