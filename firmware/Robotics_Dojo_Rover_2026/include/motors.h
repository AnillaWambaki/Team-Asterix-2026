#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

// Initialize PWM pins and PID state
void initMotors();

// Target wheel speed in encoder ticks per PID period (PID_PERIOD_MS = 50 ms).
// This is exactly what the Pi's "m <left> <right>" command carries.
void setTargetTicks(float left_ticks_per_period, float right_ticks_per_period);

// Velocity PID. Call every loop(); it only acts once per PID_PERIOD_MS.
// Stops the motors by itself if no setTargetTicks() arrives for CMD_TIMEOUT_MS.
void updatePID();

// Hard stop: zero targets, zero PWM
void stopMotors();

// Right ticks to report to the Pi: the real encoder if RIGHT_HAS_ENCODER, else
// an estimate integrated from the commanded right speed.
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

#endif // MOTORS_H
