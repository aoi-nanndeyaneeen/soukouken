//出力系
#pragma once
#include <Arduino.h>
#include <Servo.h>

class RC_servo {
private:
    int _pin, _minPWM, _maxPWM;
    float _des = 1500;
    Servo _servo;
public:
    RC_servo(int pin, int minPWM = 1000, int maxPWM = 2000) {
        _pin = pin;
        _minPWM = minPWM;
        _maxPWM = maxPWM;
    }

    void begin() {
        _servo.attach(_pin, _minPWM, _maxPWM);
    }

    void write() {
        _servo.writeMicroseconds(int(_des));
    }

    void mix(float input, float offset = 1500, float end1 = 1000, float end2 = 2000) {
        if (input < 0) {
            input = input * abs(end1 - offset) / 500;
        } else {
            input = input * abs(end2 - offset) / 500;
        }
        _des = input + offset;
    }
};

class RC_motor {
private:
    int _pin, _minPWM, _maxPWM;
    float _des = 0;
    Servo _servo;
public:
    RC_motor(int pin, int minPWM = 1000, int maxPWM = 2000) {
        _pin = pin;
        _minPWM = minPWM;
        _maxPWM = maxPWM;
    }

    void begin() {
        _servo.attach(_pin, _minPWM, _maxPWM);
    }

    void write() {
        _servo.writeMicroseconds(int(_des));
    }

    void mix(float input, float end2 = 2000) {
        input = input * abs(end2) / 2000;
        _des = input;
    }
};