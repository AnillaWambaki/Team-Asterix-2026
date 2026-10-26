#ifndef PWM_H
#define PWM_H

#include <Arduino.h>

// The four motors, in the order used everywhere in the firmware and in the
// "w <motor> <pwm>" bench command.
enum MotorId { MOTOR_RL = 0, MOTOR_RR = 1, MOTOR_FL = 2, MOTOR_FR = 3, MOTOR_COUNT = 4 };

// Set up all driver pins as outputs, held low (motors stopped).
void pwmInit();

// Drive one BTS7960. duty is -255..255: positive = RPWM side, negative = LPWM side,
// 0 = both pins low. Cheap to call every control period.
void pwmDrive(int motor, int duty);

// How many times attaching a pin to a hardware PWM channel failed (should stay 0).
int pwmAttachFailures();

#endif // PWM_H
