// ================== sensor_test.ino — Timed Raw & Normalized IR Test ==================
#include "sensors.h"

Sensors ir;
uint16_t raw[IR_SENSOR_COUNT];
uint16_t cal[IR_SENSOR_COUNT];
unsigned long lastPrint = 0;

void setup() {
    Serial.begin(115200);
    delay(300);

    // ---- Phase 1: 0s to 4s — print "beginning test" continuously ----
    unsigned long t0 = millis();
    while (millis() - t0 < 4000) {
        Serial.println("beginning test");
        delay(200);
        yield();
    }

    // ---- Phase 2: 4s to 14s (10s) — print raw values & record calMin / calMax ----
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        ir.calMin[i] = QTRX_TIMEOUT_US;
        ir.calMax[i] = 0;
    }

    unsigned long t1 = millis();
    unsigned long lastRawPrint = 0;
    while (millis() - t1 < 10000) {
        ir.readRaw(raw);
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            if (raw[i] < ir.calMin[i]) ir.calMin[i] = raw[i];
            if (raw[i] > ir.calMax[i]) ir.calMax[i] = raw[i];
        }

        if (millis() - lastRawPrint >= 150) {
            lastRawPrint = millis();
            Serial.print("raw: ");
            for (int i = 0; i < IR_SENSOR_COUNT; i++) {
                Serial.printf("%4u ", raw[i]);
            }
            Serial.println();
        }
        delay(2);
        yield();
    }

    // Print captured sensor-wise calibration bounds at 14s
    Serial.println("=== Sensor Calibration (us) ===");
    for (int i = 0; i < IR_SENSOR_COUNT; i++) {
        Serial.printf("S%d (GPIO %2u) -> calMin: %4u | calMax: %4u\n",
                      i, IR_PINS[i], ir.calMin[i], ir.calMax[i]);
    }
    Serial.println("normalised -----");
}

void loop() {
    // ---- Phase 3: After 14s — print normalized (0..1000) values continuously ----
    ir.readCalibrated(cal);

    if (millis() - lastPrint >= 150) {
        lastPrint = millis();
        Serial.print("normalised ----- ");
        for (int i = 0; i < IR_SENSOR_COUNT; i++) {
            Serial.printf("%4u ", cal[i]);
        }
        Serial.println();
    }
}