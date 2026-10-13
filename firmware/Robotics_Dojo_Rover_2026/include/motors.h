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

// Re-sync PID to the encoder counters (call after resetEncoders()).
void resetPID();

#endif // MOTORS_H
