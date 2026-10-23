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
// Wheel layout (2026-10-23): each side has a 110 rpm ENCODED motor at the REAR and a
// 200 rpm plain motor at the FRONT, wired in parallel to that side's single BTS7960
// (only 2 driver channels exist, so front and rear on a side always get the same PWM).
// Both sides now run closed-loop on their rear encoder.
#define RIGHT_HAS_ENCODER 1
// Flip an encoder's counting direction (1) if that side reports negative ticks while
// its wheels roll FORWARD. Re-check both after rearranging motors.
#define LEFT_ENC_INVERT 0
#define RIGHT_ENC_INVERT 0
// The non-encoded motors are rated 200 rpm, the encoded ones 110 rpm. Speed is
// proportional to the average voltage (PWM duty), so equal speed needs
// PWM_open = PWM_encoded * 110 / 200 = 0.55 (no load, e.g. wheels in the air).
// Tuned on the bench through the Pi: 0.61 and 0.55 both left the unencoded side too
// fast, so it is lowered to 0.50. (An ESP32-only test had driven straight at 110 vs
// 180 PWM = 0.61.)
#define OPEN_LOOP_SCALE 0.75f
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

// --- HEADING HOLD (IMU) ---
// While the Pi commands (nearly) equal wheel speeds, hold the yaw the robot had when
// the straight run began by trimming the two sides' speed targets against each other.
// Turn it OFF (0) for autonomous driving: Nav2 steers with small speed differences
// and a heading hold would fight it. The 'h 0' / 'h 1' serial command overrides at runtime.
#define HEADING_HOLD_DEFAULT 1
// +1 if the MPU6050's gz is positive when the robot turns counter-clockwise seen from
// above (the REP-103 convention the Pi uses). If the correction pushes the wrong way,
// set -1. (Twist the lifted robot by hand while driving forward and check it matches 'l'.)
#define IMU_YAW_SIGN 1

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
