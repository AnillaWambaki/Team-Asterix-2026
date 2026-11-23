#include "motors.h"
#include "pinout.h"
#include "encoders.h"
#include "driver/mcpwm.h"

// ==========================================
// CONFIG
// ==========================================
// BTS7960 PWM frequency (MCPWM).
const uint32_t PWM_FREQ_HZ = 5000;
// Must match "pid_period" (0.05 s) in the Pi's ros2_control.xacro.
const unsigned long PID_PERIOD_MS = 50;
// Stop if the Pi goes quiet (the plugin sends "m" every controller cycle).
const unsigned long CMD_TIMEOUT_MS = 500;
// 4S pack = up to 16.8 V on 12 V motors -> 12/16.8*255 = 182. Stay below it.
const int PWM_LIMIT = 220;
// A wheel at full power with no (or backwards) progress for this many periods
// is cut off until its target returns to zero (50 ms each -> 0.5 s).
const int FAULT_PERIODS = 10;
// A wheel clearly turning AGAINST its target (|ticks| >= WRONG_WAY_TICKS per period) for
// this many periods is cut at once: a wrong motor/encoder direction after rewiring.
const int WRONG_WAY_PERIODS = 6;          // 0.3 s
const float WRONG_WAY_TICKS = 3.0f;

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
// The rear (encoded) motors of each side.
static Wheel left_w = {0, 0, 0, 0, 0, 0, 0, false, 0};
static Wheel right_w = {0, 0, 0, 0, 0, 0, 0, false, 0};

// Front motors: no encoder, they copy their side's rear PWM times this scale.
static float front_scale = FRONT_PWM_SCALE;
static int front_left_pwm = 0, front_right_pwm = 0;

static unsigned long last_pid_ms = 0;
static unsigned long last_cmd_ms = 0;

// One BTS7960 = one MCPWM timer: generator A drives RPWM, generator B drives LPWM.
struct MotorOut {
    mcpwm_unit_t unit;
    mcpwm_timer_t timer;
    mcpwm_io_signals_t sig_a, sig_b;
    int rpwm_pin, lpwm_pin;
    bool invert;
};
static const MotorOut REAR_LEFT   = {MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B, RL_RPWM, RL_LPWM, RL_MOTOR_INVERT};
static const MotorOut REAR_RIGHT  = {MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM1A, MCPWM1B, RR_RPWM, RR_LPWM, RR_MOTOR_INVERT};
static const MotorOut FRONT_LEFT  = {MCPWM_UNIT_0, MCPWM_TIMER_2, MCPWM2A, MCPWM2B, FL_RPWM, FL_LPWM, FL_MOTOR_INVERT};
static const MotorOut FRONT_RIGHT = {MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM0A, MCPWM0B, FR_RPWM, FR_LPWM, FR_MOTOR_INVERT};

static void initMotorOut(const MotorOut &m) {
    mcpwm_gpio_init(m.unit, m.sig_a, m.rpwm_pin);
    mcpwm_gpio_init(m.unit, m.sig_b, m.lpwm_pin);
    mcpwm_config_t cfg = {};
    cfg.frequency = PWM_FREQ_HZ;
    cfg.cmpr_a = 0;
    cfg.cmpr_b = 0;
    cfg.counter_mode = MCPWM_UP_COUNTER;
    cfg.duty_mode = MCPWM_DUTY_MODE_0;
    mcpwm_init(m.unit, m.timer, &cfg);
}

// pwm in -PWM_LIMIT..PWM_LIMIT (out of 255). The idle input is held low; both low = brake.
static void driveMotor(const MotorOut &m, int pwm) {
    pwm = constrain(m.invert ? -pwm : pwm, -PWM_LIMIT, PWM_LIMIT);
    const mcpwm_generator_t on = pwm > 0 ? MCPWM_GEN_A : MCPWM_GEN_B;
    const mcpwm_generator_t off = pwm > 0 ? MCPWM_GEN_B : MCPWM_GEN_A;
    mcpwm_set_signal_low(m.unit, m.timer, off);
    if (pwm == 0) {
        mcpwm_set_signal_low(m.unit, m.timer, on);
        return;
    }
    mcpwm_set_duty(m.unit, m.timer, on, abs(pwm) * 100.0f / 255.0f);
    mcpwm_set_duty_type(m.unit, m.timer, on, MCPWM_DUTY_MODE_0);  // undo set_signal_low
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
    initMotorOut(REAR_LEFT);
    initMotorOut(REAR_RIGHT);
    initMotorOut(FRONT_LEFT);
    initMotorOut(FRONT_RIGHT);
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
    hh_active = false; hh_latched = false; hh_u = hh_error = hh_integral = 0;
    last_pid_ms = millis();
}

void setFrontScale(float scale) {
    front_scale = constrain(scale, 0.0f, 1.5f);
}

void getMotorDebug(int &rl_pwm, int &rr_pwm, int &fl_pwm, int &fr_pwm, float &scale, bool &fault) {
    rl_pwm = left_w.pwm;
    rr_pwm = right_w.pwm;
    fl_pwm = front_left_pwm;
    fr_pwm = front_right_pwm;
    scale = front_scale;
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
    right_w.pwm = stepPID(right_w, getRightTicks());
    // Front motors follow the rear PWM of their side: the rear PID already found the
    // duty that holds the target speed, and front_scale corrects for the faster
    // 200 rpm front motors. A rear fault (PWM 0) stops its front motor too.
    front_left_pwm = (int)(left_w.pwm * front_scale);
    front_right_pwm = (int)(right_w.pwm * front_scale);

    driveMotor(REAR_LEFT, left_w.pwm);
    driveMotor(REAR_RIGHT, right_w.pwm);
    driveMotor(FRONT_LEFT, front_left_pwm);
    driveMotor(FRONT_RIGHT, front_right_pwm);
}

void stopMotors() {
    left_w.target = right_w.target = 0;
    left_w.integral = right_w.integral = 0;
    left_w.pwm = right_w.pwm = 0;
    front_left_pwm = front_right_pwm = 0;
    driveMotor(REAR_LEFT, 0);
    driveMotor(REAR_RIGHT, 0);
    driveMotor(FRONT_LEFT, 0);
    driveMotor(FRONT_RIGHT, 0);
}
