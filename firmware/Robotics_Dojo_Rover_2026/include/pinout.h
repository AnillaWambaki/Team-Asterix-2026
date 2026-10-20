#ifndef PINOUT_H
#define PINOUT_H

// --- BTS7960 MOTOR DRIVERS ---
#define L_RPWM 4
#define L_LPWM 5
#define R_RPWM 6
#define R_LPWM 7

// --- ENCODERS ---
// Left encoder wired to GPIO47 (C1) / GPIO48 (C2). Note: on Freenove
// ESP32-S3 boards GPIO48 may also drive the on-board RGB LED - if left ticks
// jump with the wheel still, or the LED flickers, move C2 to GPIO16.
#define L_ENC_A 47
#define L_ENC_B 48
#define R_ENC_A 17
#define R_ENC_B 18

// --- BENCH-MEASURED WIRING FLAGS ---
// Only the encoded (L_) side has encoders. The other side runs open-loop and its
// ticks reported to the Pi are estimated from the commanded speed.
#define RIGHT_HAS_ENCODER 0
// The non-encoded motors are rated 200 rpm, the encoded ones 110 rpm. Speed is
// proportional to the average voltage (PWM duty), so equal speed needs
// PWM_open = PWM_encoded * 110 / 200 = 0.55 (no load, e.g. wheels in the air).
// Tuned on the bench through the Pi: 0.61 and 0.55 both left the unencoded side too
// fast, so it is lowered to 0.50. (An ESP32-only test had driven straight at 110 vs
// 180 PWM = 0.61.)
#define OPEN_LOOP_SCALE 0.50f
// Bench-measured motor polarity: with + commands both sides drove toward the
// back of the robot (the end opposite the ultrasonic sensor), so both are
// inverted. The left encoder direction was already correct (back = negative).
#define LEFT_MOTOR_INVERT 0
#define RIGHT_MOTOR_INVERT 1

// Whether to swap the Pi's left/right wheel commands. Bench-measured with
// teleop: with the swap on, 'j' (turn left) turned the robot right and every
// mirrored key pair (u/o, m/.) was inverted while forward/back were fine, so
// the Pi's left wheel is the encoded (L_ pins) side. Leave off.
#define SWAP_SIDES 0

// --- I2C / MPU6050 ---
#define IMU_SDA 8
#define IMU_SCL 9

// --- PERIPHERALS ---
#define SERVO1_PWM 10
#define SERVO2_PWM 13
#define ULTRA_TRIG 11
#define ULTRA_ECHO 12

// --- UART TO RASPBERRY PI 5 ---
#define PI_RX 41
#define PI_TX 42

#endif // PINOUT_H