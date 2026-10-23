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

// Heading hold (IMU), see pinout.h. Gains act on the yaw error and yaw rate and give a
// differential speed trim in ticks per period.
// A wheel clearly turning AGAINST its target (|ticks| >= WRONG_WAY_TICKS per period) for
// this many periods is cut at once: a wrong motor/encoder direction after rewiring.
const int WRONG_WAY_PERIODS = 6;          // 0.3 s
const float WRONG_WAY_TICKS = 3.0f;

const float HH_KP = 60.0f;        // ticks per rad of heading error
const float HH_KI = 25.0f;        // ticks per rad*s (removes a constant left/right mismatch)
const float HH_KD = 15.0f;        // ticks per rad/s (damping, from the gyro)
const float HH_MAX_FRAC = 0.30f;  // trim never exceeds 30% of the commanded speed
const float HH_MIN_TICKS = 8.0f;  // below this the wheels are too slow to steer sensibly
const float HH_FAULT_RAD = 0.52f; // ~30 deg off: assume a wrong IMU sign / slip, stop correcting

struct Wheel {
    float target;       // ticks per period
    float trim;         // heading-hold offset added to the target
    float integral;
    float prev_error;
    long prev_ticks;
    int bad_periods;
    int wrong_way;
    bool fault;
    int pwm;            // last applied (for debug)
};
static Wheel left_w = {0, 0, 0, 0, 0, 0, 0, false, 0};
static Wheel right_w = {0, 0, 0, 0, 0, 0, 0, false, 0};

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
        w.wrong_way = 0;
        w.fault = false;
        return 0;
    }
    if (w.fault) return 0;

    const float target = w.target + w.trim;   // trim comes from the heading hold
    float error = target - measured;
    w.integral += error;
    // anti-windup: integral term alone can't exceed the PWM limit
    float i_max = (Ki > 0) ? PWM_LIMIT / Ki : 0;
    w.integral = constrain(w.integral, -i_max, i_max);

    float out = Kp * error + Ki * w.integral + Kd * (error - w.prev_error);
    w.prev_error = error;

    // Wrong-direction guard: clearly moving against the target -> cut now.
    if (measured * target < 0 && fabsf(measured) >= WRONG_WAY_TICKS) {
        if (++w.wrong_way >= WRONG_WAY_PERIODS) {
            w.fault = true;
            return 0;
        }
    } else {
        w.wrong_way = 0;
    }

    // Runaway / dead-encoder guard: full power but not moving, or moving the
    // wrong way (e.g. an inverted encoder makes the PID push harder and harder).
    bool saturated = fabsf(out) >= PWM_LIMIT;
    bool no_progress = (measured * target) <= 0;
    if (saturated && no_progress) {
        if (++w.bad_periods >= FAULT_PERIODS) {
            w.fault = true;
            return 0;
        }
    } else {
        w.bad_periods = 0;
    }

    // Learn the PWM-per-tick ratio while tracking well.
    if (fabsf(target) >= 3.0f && fabsf(error) < 0.15f * fabsf(target)) {
        ff_ratio = 0.8f * ff_ratio + 0.2f * (fabsf(out) / fabsf(target));
    }
    return (int)out;
}

// ---------- heading hold state ----------
static bool hh_enabled = HEADING_HOLD_DEFAULT;
static bool hh_active = false;
static bool hh_latched = false;
static float hh_target = 0, hh_integral = 0, hh_error = 0, hh_u = 0;
static float yaw_now = 0, gz_now = 0;

void setHeadingState(float yaw, float gz) { yaw_now = yaw; gz_now = gz; }

void setHeadingHold(bool enabled) {
    hh_enabled = enabled;
    if (!enabled) { hh_active = false; hh_latched = false; hh_u = 0; left_w.trim = right_w.trim = 0; }
}

void getHeadingDebug(bool &active, float &yaw_error, float &trim, bool &latched) {
    active = hh_active; yaw_error = hh_error; trim = hh_u; latched = hh_latched;
}

// Called once per PID period, before the wheels are stepped.
static void updateHeadingHold() {
    const float tl = left_w.target, tr = right_w.target;   // commanded (Pi) speeds
    // "straight": both wheels commanded the same direction at (nearly) the same speed
    const float mag = fmaxf(fabsf(tl), fabsf(tr));
    const bool straight = hh_enabled && tl * tr > 0 && mag >= HH_MIN_TICKS &&
                          fabsf(tl - tr) <= 0.02f * mag + 0.5f;
    if (!straight) {
        hh_active = false; hh_latched = false;
        hh_u = hh_error = hh_integral = 0;
        left_w.trim = right_w.trim = 0;
        return;
    }
    if (!hh_active) {                      // a straight run just started: lock this heading
        hh_active = true;
        hh_target = yaw_now;
        hh_integral = 0;
    }
    if (hh_latched) { left_w.trim = right_w.trim = 0; return; }

    const float dt = PID_PERIOD_MS / 1000.0f;
    float err = hh_target - yaw_now;       // >0: robot has turned clockwise, needs CCW
    while (err > PI) err -= 2 * PI;
    while (err < -PI) err += 2 * PI;
    hh_error = err;
    if (fabsf(err) > HH_FAULT_RAD) {       // wrong IMU sign or heavy slip: stop correcting
        hh_latched = true; hh_u = 0;
        left_w.trim = right_w.trim = 0;
        return;
    }
    const float lim = HH_MAX_FRAC * mag;
    hh_integral = constrain(hh_integral + err * dt, -lim / HH_KI, lim / HH_KI);
    hh_u = constrain(IMU_YAW_SIGN * (HH_KP * err + HH_KI * hh_integral - HH_KD * gz_now), -lim, lim);

    // u > 0 = turn counter-clockwise: the Pi's right wheel speeds up, its left wheel slows.
    // Signed speeds, so this is correct for reversing as well.
#if SWAP_SIDES
    left_w.trim = +hh_u;  right_w.trim = -hh_u;
#else
    left_w.trim = -hh_u;  right_w.trim = +hh_u;
#endif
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
    left_w = {left_w.target, 0, 0, 0, getLeftTicks(), 0, 0, false, 0};
    right_w = {right_w.target, 0, 0, 0, getRightTicks(), 0, 0, false, 0};
    right_ticks_est = 0;
    hh_active = false; hh_latched = false; hh_u = hh_error = hh_integral = 0;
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

    updateHeadingHold();

    left_w.pwm = stepPID(left_w, getLeftTicks());
#if RIGHT_HAS_ENCODER
    right_w.pwm = stepPID(right_w, getRightTicks());
#else
    // No encoder: open-loop, slaved to the encoded side. Use the PWM it is
    // currently needing per commanded tick (identical motors then run at the
    // same speed); fall back to the learned ratio when the encoded side idles.
    float ratio = ff_ratio;
    if (left_w.target != 0.0f && !left_w.fault && left_w.pwm != 0) {
        ratio = fabsf((float)left_w.pwm) / fabsf(left_w.target + left_w.trim);
    }
    // The encoded side tops out at PWM_LIMIT, so the open-loop side never needs more
    // than PWM_LIMIT * OPEN_LOOP_SCALE to keep up with it: cap it there, which keeps
    // the 200 rpm motors well under their rated voltage.
    const int open_max = (int)(PWM_LIMIT * OPEN_LOOP_SCALE) + 1;
    right_w.pwm = constrain((int)((right_w.target + right_w.trim) * ratio * OPEN_LOOP_SCALE), -open_max, open_max);
    // A stall/runaway cut on the encoded side stops this side too.
    if (left_w.fault) right_w.pwm = 0;
    right_ticks_est += right_w.target;   // commanded, without the heading trim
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
