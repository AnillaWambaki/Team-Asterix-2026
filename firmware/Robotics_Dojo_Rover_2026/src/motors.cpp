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
// A wheel at full power with no (or backwards) progress for this many periods
// is cut off until its target returns to zero (50 ms each -> 0.5 s).
const int FAULT_PERIODS = 10;

// PID in "ticks per period" units. Starting values - tune on the bench.
float Kp = 0.5;
float Ki = 0.2;
float Kd = 0.0;

struct Wheel {
    float target;       // ticks per period
    float integral;
    float prev_error;
    long prev_ticks;
    int bad_periods;
    bool fault;
    int pwm;            // last applied (for debug)
};
static Wheel left_w = {0, 0, 0, 0, 0, false, 0};
static Wheel right_w = {0, 0, 0, 0, 0, false, 0};

// PWM needed per (tick per period). Learned from the encoded left wheels and
// used to drive the right side, which has no encoder, open-loop.
static float ff_ratio = 1.0f;
static float right_ticks_est = 0;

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
        w.bad_periods = 0;
        w.fault = false;
        return 0;
    }
    if (w.fault) return 0;

    float error = w.target - measured;
    w.integral += error;
    // anti-windup: integral term alone can't exceed the PWM limit
    float i_max = (Ki > 0) ? PWM_LIMIT / Ki : 0;
    w.integral = constrain(w.integral, -i_max, i_max);

    float out = Kp * error + Ki * w.integral + Kd * (error - w.prev_error);
    w.prev_error = error;

    // Runaway / dead-encoder guard: full power but not moving, or moving the
    // wrong way (e.g. an inverted encoder makes the PID push harder and harder).
    bool saturated = fabsf(out) >= PWM_LIMIT;
    bool no_progress = (measured * w.target) <= 0;
    if (saturated && no_progress) {
        if (++w.bad_periods >= FAULT_PERIODS) {
            w.fault = true;
            return 0;
        }
    } else {
        w.bad_periods = 0;
    }

    // Learn the PWM-per-tick ratio while tracking well.
    if (fabsf(w.target) >= 3.0f && fabsf(error) < 0.15f * fabsf(w.target)) {
        ff_ratio = 0.8f * ff_ratio + 0.2f * (fabsf(out) / fabsf(w.target));
    }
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
    left_w = {left_w.target, 0, 0, getLeftTicks(), 0, false, 0};
    right_w = {right_w.target, 0, 0, getRightTicks(), 0, false, 0};
    right_ticks_est = 0;
    last_pid_ms = millis();
}

long getRightTicksReported() {
#if RIGHT_HAS_ENCODER
    return getRightTicks();
#else
    return (long)right_ticks_est;
#endif
}

void getMotorDebug(int &left_pwm, int &right_pwm, float &ratio, bool &fault) {
    left_pwm = left_w.pwm;
    right_pwm = right_w.pwm;
    ratio = ff_ratio;
    fault = left_w.fault || right_w.fault;
}

void updatePID() {
    unsigned long now = millis();
    if (now - last_pid_ms < PID_PERIOD_MS) return;
    last_pid_ms = now;

    if ((left_w.target != 0.0f || right_w.target != 0.0f) &&
        now - last_cmd_ms > CMD_TIMEOUT_MS) {
        left_w.target = right_w.target = 0; // comms watchdog
    }

    left_w.pwm = stepPID(left_w, getLeftTicks());
#if RIGHT_HAS_ENCODER
    right_w.pwm = stepPID(right_w, getRightTicks());
#else
    // No encoder: open-loop, slaved to the encoded side. Use the PWM it is
    // currently needing per commanded tick (identical motors then run at the
    // same speed); fall back to the learned ratio when the encoded side idles.
    float ratio = ff_ratio;
    if (left_w.target != 0.0f && !left_w.fault && left_w.pwm != 0) {
        ratio = fabsf((float)left_w.pwm) / fabsf(left_w.target);
    }
    // The encoded side tops out at PWM_LIMIT, so the open-loop side never needs more
    // than PWM_LIMIT * OPEN_LOOP_SCALE to keep up with it: cap it there, which keeps
    // the 200 rpm motors well under their rated voltage.
    const int open_max = (int)(PWM_LIMIT * OPEN_LOOP_SCALE) + 1;
    right_w.pwm = constrain((int)(right_w.target * ratio * OPEN_LOOP_SCALE), -open_max, open_max);
    // A stall/runaway cut on the encoded side stops this side too.
    if (left_w.fault) right_w.pwm = 0;
    right_ticks_est += right_w.target;
#endif

    driveMotor(L_RPWM, L_LPWM, LEFT_MOTOR_INVERT ? -left_w.pwm : left_w.pwm);
    driveMotor(R_RPWM, R_LPWM, RIGHT_MOTOR_INVERT ? -right_w.pwm : right_w.pwm);
}

void stopMotors() {
    left_w.target = right_w.target = 0;
    left_w.integral = right_w.integral = 0;
    left_w.pwm = right_w.pwm = 0;
    driveMotor(L_RPWM, L_LPWM, 0);
    driveMotor(R_RPWM, R_LPWM, 0);
}
