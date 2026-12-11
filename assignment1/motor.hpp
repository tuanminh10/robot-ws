#pragma once

#include <algorithm>

class Motor {
public:
    Motor(int pwm_pin, int in1_pin, int in2_pin)
        : pwm_pin_(pwm_pin), in1_pin_(in1_pin), in2_pin_(in2_pin) {}

    void setSpeed(float speed) {
        speed = std::clamp(speed, -1.0f, 1.0f);
        applyHardware(speed);
    }

    void stop() {
        setSpeed(0.0f);
    }

    ~Motor() {
        stop();
    }

private:
    int pwm_pin_;
    int in1_pin_;
    int in2_pin_;

    void applyHardware(float speed);
};
