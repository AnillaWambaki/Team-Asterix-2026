#include "motors.h"
#include "pinout.h"
#include "encoders.h"

// ==========================================
// CONFIG
// ==========================================
// Must match "pid_period" (0.05 s) in the Pi's ros2_control.xacro.
const unsigned long PID_PERIOD_MS = 50;
// Stop if the Pi goes quiet (the plugin sends "m" every controller cycle).
const unsigned long CMD_TIMEOUT_MS = 500;
// 4S pack = up to 16.8 V on 12 V motors -> 12/16.8*255 = 182. Stay below it.
const int PWM_LIMIT = 180;

// PID in "ticks per period" units. Starting values - tune on the bench.
float Kp = 0.4;
float Ki = 0.1;
float Kd = 0.0;

struct Wheel {
    float target;       // ticks per period
    float integral;
    float prev_error;
    long prev_ticks;
};
static Wheel left_w = {0, 0, 0, 0};
static Wheel right_w = {0, 0, 0, 0};

static unsigned long last_pid_ms = 0;
static unsigned long last_cmd_ms = 0;

static void driveMotor(int rpwm_pin, int lpwm_pin, int pwm) {
    pwm = constrain(pwm, -PWM_LIMIT, PWM_LIMIT);
    analogWrite(rpwm_pin, pwm > 0 ? pwm : 0);
    analogWrite(lpwm_pin, pwm < 0 ? -pwm : 0);
}

static int stepPID(Wheel &w, long ticks) {
    float measured = (float)(ticks - w.prev_ticks); // ticks this period
    w.prev_ticks = ticks;

    if (w.target == 0.0f) {
        w.integral = 0;
        w.prev_error = 0;
        return 0;
    }

    float error = w.target - measured;
    w.integral += error;
    // anti-windup: integral term alone can't exceed the PWM limit
    float i_max = (Ki > 0) ? PWM_LIMIT / Ki : 0;
    w.integral = constrain(w.integral, -i_max, i_max);

    float out = Kp * error + Ki * w.integral + Kd * (error - w.prev_error);
    w.prev_error = error;
    return (int)out;
}

void initMotors() {
    pinMode(L_RPWM, OUTPUT);
    pinMode(L_LPWM, OUTPUT);
    pinMode(R_RPWM, OUTPUT);
    pinMode(R_LPWM, OUTPUT);
    analogWriteFrequency(5000);
    stopMotors();
}

void setTargetTicks(float left, float right) {
    left_w.target = left;
    right_w.target = right;
    last_cmd_ms = millis();
}

void resetPID() {
    left_w = {left_w.target, 0, 0, getLeftTicks()};
    right_w = {right_w.target, 0, 0, getRightTicks()};
    last_pid_ms = millis();
}

void updatePID() {
    unsigned long now = millis();
    if (now - last_pid_ms < PID_PERIOD_MS) return;
    last_pid_ms = now;

    if ((left_w.target != 0.0f || right_w.target != 0.0f) &&
        now - last_cmd_ms > CMD_TIMEOUT_MS) {
        left_w.target = right_w.target = 0; // comms watchdog
    }

    int l = stepPID(left_w, getLeftTicks());
    int r = stepPID(right_w, getRightTicks());
    driveMotor(L_RPWM, L_LPWM, l);
    driveMotor(R_RPWM, R_LPWM, r);
}

void stopMotors() {
    left_w.target = right_w.target = 0;
    left_w.integral = right_w.integral = 0;
    driveMotor(L_RPWM, L_LPWM, 0);
    driveMotor(R_RPWM, R_LPWM, 0);
}
