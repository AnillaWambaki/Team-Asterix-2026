#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// Four independent BTS7960 drivers:
//   rear  left / right : encoded 110 rpm motors  -> closed-loop velocity PID
//   front left / right : un-encoded 200 rpm motors -> follow their side's rear PWM
//                        (scaled by the front scale), so all four wheels turn at the
//                        same ground speed.

// Initialize PWM pins and PID state
void initMotors();

// Target wheel speed in encoder ticks per PID period (PID_PERIOD_MS = 50 ms).
// This is exactly what the Pi's "m <left> <right>" command carries. Targets are
// ramped (slew-limited) inside, so a step command never gives a current spike.
void setTargetTicks(float left_ticks_per_period, float right_ticks_per_period);

// Velocity PID. Call every loop(); it only acts once per PID_PERIOD_MS.
// Stops the motors by itself if no setTargetTicks() arrives for CMD_TIMEOUT_MS.
void updatePID();

// Hard stop: zero targets, zero PWM
void stopMotors();

// Right ticks to report to the Pi (the right rear wheel's real encoder).
long getRightTicksReported();

// Debug: last PWM per side, learned PWM-per-tick ratio, runaway fault flag.
void getMotorDebug(int &left_pwm, int &right_pwm, float &ff_ratio, bool &fault);

// Heading hold: feed the IMU yaw (rad, CCW+, wrapped to +/-pi) and yaw rate (rad/s) every loop.
void setHeadingState(float yaw, float gz);
void setHeadingHold(bool enabled);
// Debug: hold active, yaw error (rad), and the speed trim in ticks per period.
void getHeadingDebug(bool &active, float &yaw_error, float &trim, bool &latched);

// Re-sync PID to the encoder counters (call after resetEncoders()).
void resetPID();

// ---- front axle matching ----
// front PWM = rear PWM of the same side * scale. Changes take effect immediately.
void setFrontScale(float left, float right);
void getFrontScale(float &left, float &right);

// ---- bench / commissioning ----
// Drive ONE motor with a raw PWM (-PWM_LIMIT..PWM_LIMIT, after polarity). Index order:
// 0 = rear-left, 1 = rear-right, 2 = front-left, 3 = front-right. Open loop; stops by
// itself CMD_TIMEOUT_MS after the last call.
void setRawMotor(int motor, int pwm);
// Flip the drive direction of one motor at runtime (starts at *_MOTOR_INVERT).
void setMotorInvert(int motor, bool invert);
bool getMotorInvert(int motor);
// PWM actually being applied to each motor (index order above), after slew limiting.
void getOutputPwm(int out[4]);

#endif // MOTORS_H
