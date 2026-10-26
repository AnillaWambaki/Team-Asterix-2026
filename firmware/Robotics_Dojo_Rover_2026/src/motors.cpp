#include "motors.h"
#include "pinout.h"
#include "encoders.h"
#include "pwm.h"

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

// Soft start / soft stop - keeps the battery current gentle.
// 1) The speed target is ramped: it may change by at most this many ticks per period
//    per period. 10 -> ~0.57 m/s^2 with the 1980 tick/rev, 45 mm wheels, which is
//    just above the Pi controller's 0.6 m/s^2 limit, so Nav2 is not slowed down.
const float TARGET_SLEW = 10.0f;
// 2) Backstop: the PWM of every motor may change by at most this much per period
//    (0 -> 180 takes 8 periods = 0.4 s), whatever the PID or a bench command asks for.
const int PWM_SLEW = 24;

// PID in "ticks per period" units. Starting values - tune on the bench.
float Kp = 0.5;
float Ki = 0.2;
float Kd = 0.0;

// Heading hold (IMU), see pinout.h. Gains act on the yaw error and yaw rate and give a
// differential speed trim in ticks per period.
const float HH_KP = 60.0f;        // ticks per rad of heading error
const float HH_KI = 25.0f;        // ticks per rad*s (removes a constant left/right mismatch)
const float HH_KD = 15.0f;        // ticks per rad/s (damping, from the gyro)
const float HH_MAX_FRAC = 0.30f;  // trim never exceeds 30% of the commanded speed
const float HH_MIN_TICKS = 8.0f;  // below this the wheels are too slow to steer sensibly
const float HH_FAULT_RAD = 0.52f; // ~30 deg off: assume a wrong IMU sign / slip, stop correcting

struct Wheel {
    float target;       // ticks per period commanded by the Pi
    float ref;          // the ramped target the PID actually tracks
    float trim;         // heading-hold offset added to the reference
    float integral;
    float prev_error;
    long prev_ticks;
    int bad_periods;
    bool fault;
    int pwm;            // PID output (before slew limiting), for debug
};
// Only the two REAR wheels have encoders, so only they have a Wheel (PID).
static Wheel left_w = {0, 0, 0, 0, 0, 0, 0, false, 0};
static Wheel right_w = {0, 0, 0, 0, 0, 0, 0, false, 0};

// PWM needed per (tick per period). Learned from the rear wheels while they track well;
// only reported through the 'd' debug command.
static float ff_ratio = 1.0f;

// Front axle: front PWM = rear PWM of the same side * scale.
static float front_scale_l = FRONT_SCALE_L;
static float front_scale_r = FRONT_SCALE_R;

// Per-motor output stage. Index order = MotorId in pwm.h (RL, RR, FL, FR).
static bool motor_invert[MOTOR_COUNT] = {RL_MOTOR_INVERT, RR_MOTOR_INVERT,
                                         FL_MOTOR_INVERT, FR_MOTOR_INVERT};
static int want_pwm[MOTOR_COUNT] = {0, 0, 0, 0};   // what the control law asks for
static int out_pwm[MOTOR_COUNT] = {0, 0, 0, 0};    // what is applied (slew-limited)

// Bench mode: raw per-motor PWM, valid until raw_until_ms (0 = off).
static unsigned long raw_until_ms = 0;
static int raw_pwm[MOTOR_COUNT] = {0, 0, 0, 0};

static unsigned long last_pid_ms = 0;
static unsigned long last_cmd_ms = 0;

static float slewToward(float cur, float tgt, float step) {
    const float d = tgt - cur;
    if (d > step) return cur + step;
    if (d < -step) return cur - step;
    return tgt;
}

// Push want_pwm[] to the drivers. immediate = skip the slew limit (stops and faults).
static void applyOutputs(bool immediate) {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        const int w = constrain(want_pwm[m], -PWM_LIMIT, PWM_LIMIT);
        if (immediate) {
            out_pwm[m] = w;
        } else {
            out_pwm[m] += constrain(w - out_pwm[m], -PWM_SLEW, PWM_SLEW);
        }
        pwmDrive(m, motor_invert[m] ? -out_pwm[m] : out_pwm[m]);
    }
}

static void hardStop() {
    left_w.target = right_w.target = 0;
    left_w.ref = right_w.ref = 0;
    left_w.integral = right_w.integral = 0;
    left_w.pwm = right_w.pwm = 0;
    raw_until_ms = 0;
    for (int m = 0; m < MOTOR_COUNT; m++) { want_pwm[m] = 0; raw_pwm[m] = 0; }
    applyOutputs(true);
}

static int stepPID(Wheel &w, long ticks) {
    float measured = (float)(ticks - w.prev_ticks); // ticks this period
    w.prev_ticks = ticks;

    // Ramp the reference toward the commanded target (soft start / soft stop).
    w.ref = slewToward(w.ref, w.target, TARGET_SLEW);

    if (w.target == 0.0f && w.ref == 0.0f) {
        w.integral = 0;
        w.prev_error = 0;
        w.bad_periods = 0;
        w.fault = false;
        return 0;
    }
    if (w.fault) return 0;

    const float target = w.ref + w.trim;   // trim comes from the heading hold
    float error = target - measured;
    w.integral += error;
    // anti-windup: integral term alone can't exceed the PWM limit
    float i_max = (Ki > 0) ? PWM_LIMIT / Ki : 0;
    w.integral = constrain(w.integral, -i_max, i_max);

    float out = Kp * error + Ki * w.integral + Kd * (error - w.prev_error);
    w.prev_error = error;

    // Never drive against the direction of travel (that would be a braking current
    // spike): the output may fall to 0 but not change sign. Stop the integrator from
    // winding up further while it is held at 0.
    if (w.ref > 0 && out < 0) {
        out = 0;
        if (error < 0) w.integral -= error;
    } else if (w.ref < 0 && out > 0) {
        out = 0;
        if (error > 0) w.integral -= error;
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
    pwmInit();
    stopMotors();
}

void setTargetTicks(float left, float right) {
    left_w.target = left;
    right_w.target = right;
    raw_until_ms = 0;                 // a drive command ends any bench test
    last_cmd_ms = millis();
}

static void resetWheel(Wheel &w, long ticks) {
    w = {w.target, 0, 0, 0, 0, ticks, 0, false, 0};
}

void resetPID() {
    resetWheel(left_w, getLeftTicks());
    resetWheel(right_w, getRightTicks());
    hh_active = false; hh_latched = false; hh_u = hh_error = hh_integral = 0;
    last_pid_ms = millis();
}

long getRightTicksReported() {
    return getRightTicks();
}

void getMotorDebug(int &left_pwm, int &right_pwm, float &ratio, bool &fault) {
    left_pwm = left_w.pwm;
    right_pwm = right_w.pwm;
    ratio = ff_ratio;
    fault = left_w.fault || right_w.fault;
}

void setFrontScale(float left, float right) {
    front_scale_l = constrain(left, 0.0f, 2.0f);
    front_scale_r = constrain(right, 0.0f, 2.0f);
}

void getFrontScale(float &left, float &right) {
    left = front_scale_l;
    right = front_scale_r;
}

void setRawMotor(int motor, int pwm) {
    if (motor < 0 || motor >= MOTOR_COUNT) return;
    if (raw_until_ms == 0) hardStop();   // entering bench mode: everything off first
    raw_pwm[motor] = constrain(pwm, -PWM_LIMIT, PWM_LIMIT);
    raw_until_ms = millis() + CMD_TIMEOUT_MS;
}

void setMotorInvert(int motor, bool invert) {
    if (motor < 0 || motor >= MOTOR_COUNT) return;
    motor_invert[motor] = invert;
}

bool getMotorInvert(int motor) {
    return (motor >= 0 && motor < MOTOR_COUNT) ? motor_invert[motor] : false;
}

void getOutputPwm(int out[4]) {
    for (int m = 0; m < MOTOR_COUNT; m++) out[m] = out_pwm[m];
}

static int frontFollow(int rear_pwm, float scale) {
    return constrain((int)lroundf(rear_pwm * scale), -PWM_LIMIT, PWM_LIMIT);
}

void updatePID() {
    unsigned long now = millis();
    if (now - last_pid_ms < PID_PERIOD_MS) return;
    last_pid_ms = now;

    // Bench mode ("w" command): raw PWM, no PID, until the 0.5 s timeout runs out.
    if (raw_until_ms != 0) {
        if ((long)(now - raw_until_ms) < 0) {
            for (int m = 0; m < MOTOR_COUNT; m++) want_pwm[m] = raw_pwm[m];
            applyOutputs(false);
            return;
        }
        hardStop();                   // timed out
    }

    if ((left_w.target != 0.0f || right_w.target != 0.0f) &&
        now - last_cmd_ms > CMD_TIMEOUT_MS) {
        hardStop();                   // comms watchdog
    }

    updateHeadingHold();

    // Both rear wheels are closed loop on their own encoders.
    left_w.pwm = stepPID(left_w, getLeftTicks());
    right_w.pwm = stepPID(right_w, getRightTicks());

    // A stalled / mis-wired rear wheel (see the guard in stepPID) stops everything,
    // otherwise the robot would drive in circles on the remaining motors.
    if (left_w.fault || right_w.fault) {
        for (int m = 0; m < MOTOR_COUNT; m++) want_pwm[m] = 0;
        applyOutputs(true);
        return;
    }

    want_pwm[MOTOR_RL] = left_w.pwm;
    want_pwm[MOTOR_RR] = right_w.pwm;
    // Front wheels have no encoder: copy their side's rear PWM, scaled for the faster
    // 200 rpm motors, so front and rear turn at the same speed.
    want_pwm[MOTOR_FL] = frontFollow(left_w.pwm, front_scale_l);
    want_pwm[MOTOR_FR] = frontFollow(right_w.pwm, front_scale_r);
    applyOutputs(false);
}

void stopMotors() {
    hardStop();
}
