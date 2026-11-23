#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// Initialize the four motor PWM outputs (MCPWM) and PID state
void initMotors();

// Target wheel speed in encoder ticks per PID period (PID_PERIOD_MS = 50 ms).
// This is exactly what the Pi's "m <left> <right>" command carries.
void setTargetTicks(float left_ticks_per_period, float right_ticks_per_period);

// Velocity PID on the rear (encoded) motors; the front motors follow their side's
// rear PWM. Call every loop(); it only acts once per PID_PERIOD_MS.
// Stops the motors by itself if no setTargetTicks() arrives for CMD_TIMEOUT_MS.
void updatePID();

// Hard stop: zero targets, zero PWM
void stopMotors();

// Front PWM = rear PWM * scale (starts at FRONT_PWM_SCALE; not saved across resets).
void setFrontScale(float scale);

// Debug: last PWM per motor (rear left/right, front left/right), front scale, runaway fault flag.
void getMotorDebug(int &rl_pwm, int &rr_pwm, int &fl_pwm, int &fr_pwm, float &front_scale, bool &fault);

// Heading hold: feed the IMU yaw (rad, CCW+, wrapped to +/-pi) and yaw rate (rad/s) every loop.
void setHeadingState(float yaw, float gz);
void setHeadingHold(bool enabled);
// Debug: hold active, yaw error (rad), and the speed trim in ticks per period.
void getHeadingDebug(bool &active, float &yaw_error, float &trim, bool &latched);

// Re-sync PID to the encoder counters (call after resetEncoders()).
void resetPID();

#endif // MOTORS_H
