// ================== motor.h — Basic TB6612FNG Dual Motor Driver ==================
#pragma once
#include <Arduino.h>

#if __has_include("../config.h")
  #include "../config.h"
#elif __has_include("config.h")
  #include "config.h"
#else
  #error "config.h not found! Place config.h in the project root or sketch folder."
#endif

class Motors {
public:
    int16_t pwmL = 0;
    int16_t pwmR = 0;

    // Initialize all 6 TB6612FNG pins and stop both motors
    void begin() {
        pinMode(PIN_PWMA, OUTPUT);
        pinMode(PIN_AIN1, OUTPUT);
        pinMode(PIN_AIN2, OUTPUT);
        pinMode(PIN_PWMB, OUTPUT);
        pinMode(PIN_BIN1, OUTPUT);
        pinMode(PIN_BIN2, OUTPUT);
        stop();
    }

    // Run left and right motors with signed PWM (-255..+255)
    void setMotors(int leftPwm, int rightPwm) {
        pwmL = (int16_t)constrain(leftPwm,  -255, 255);
        pwmR = (int16_t)constrain(rightPwm, -255, 255);
        driveChannel(PIN_AIN1, PIN_AIN2, PIN_PWMA, pwmL * LEFT_MOTOR_DIR);
        driveChannel(PIN_BIN1, PIN_BIN2, PIN_PWMB, pwmR * RIGHT_MOTOR_DIR);
    }

    // Coast stop (IN1=LOW, IN2=LOW)
    void stop() {
        pwmL = pwmR = 0;
        digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);  analogWrite(PIN_PWMA, 0);
        digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);  analogWrite(PIN_PWMB, 0);
    }

    // Active short-brake (IN1=HIGH, IN2=HIGH on TB6612FNG)
    void brake() {
        pwmL = pwmR = 0;
        digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, HIGH); analogWrite(PIN_PWMA, 0);
        digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, HIGH); analogWrite(PIN_PWMB, 0);
    }

private:
    void driveChannel(uint8_t in1, uint8_t in2, uint8_t pwmPin, int spd) {
        if (spd > 0) {
            digitalWrite(in1, HIGH);
            digitalWrite(in2, LOW);
            analogWrite(pwmPin, spd);
        } else if (spd < 0) {
            digitalWrite(in1, LOW);
            digitalWrite(in2, HIGH);
            analogWrite(pwmPin, -spd);
        } else {
            digitalWrite(in1, LOW);
            digitalWrite(in2, LOW);
            analogWrite(pwmPin, 0);
        }
    }
};
