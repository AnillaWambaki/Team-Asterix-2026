#ifndef PINOUT_H
#define PINOUT_H

// --- BTS7960 MOTOR DRIVERS (one per motor) ---
// Wheel layout (2026-10-24): each side has a 110 rpm ENCODED motor at the REAR and a
// 200 rpm plain motor at the FRONT, and every motor has its own BTS7960. The rear
// motors run closed-loop on their encoder; each front motor copies its side's rear
// PWM scaled by FRONT_PWM_SCALE. The PWM comes from the MCPWM peripheral, not LEDC:
// 8 motor signals + 2 servos would not fit in the S3's 8 LEDC channels.
// Rear drivers stay on the old two-driver pins.
#define RL_RPWM 4
#define RL_LPWM 5
#define RR_RPWM 6
#define RR_LPWM 7
// Front drivers on free GPIOs (avoid 0/3/45/46 strapping, 19/20 USB, and 35-37, which
// the Freenove ESP32-S3 WROOM's octal PSRAM uses).
#define FL_RPWM 1
#define FL_LPWM 2
#define FR_RPWM 21
#define FR_LPWM 38

// --- ENCODERS (rear motors) ---
// Rear-left encoder moved off GPIO47/48 (GPIO48 also drives the Freenove board's
// RGB LED) to GPIO15 (C1) / GPIO16 (C2).
#define L_ENC_A 15
#define L_ENC_B 16
#define R_ENC_A 17
#define R_ENC_B 18

// --- BENCH-MEASURED WIRING FLAGS ---
// Flip an encoder's counting direction (1) if that side reports negative ticks while
// its wheels roll FORWARD (check with 'b').
#define LEFT_ENC_INVERT 0
#define RIGHT_ENC_INVERT 0
// Front PWM = rear PWM * FRONT_PWM_SCALE. The rear motors are rated 110 rpm, the front
// ones 200 rpm, and speed is proportional to PWM duty, so equal wheel speed needs
// 110 / 200 = 0.55 (no load). Tune on the ground with 'f <scale>' (not saved), then
// put the value here. Too high: the front wheels push and the rear PID backs off.
#define FRONT_PWM_SCALE 0.55f
// Motor polarity: set a flag to 1 if that motor turns backwards on a + command
// (+ = toward the ultrasonic sensor end). Check each wheel on its own with 'm 10 0'
// / 'm 0 10'. Rear values carried over from the two-driver layout.
#define RL_MOTOR_INVERT 0
#define RR_MOTOR_INVERT 1
#define FL_MOTOR_INVERT 0
#define FR_MOTOR_INVERT 1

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
#define HEADING_HOLD_DEFAULT 0
// +1 if the MPU6050's gz is positive when the robot turns counter-clockwise seen from
// above (the REP-103 convention the Pi uses). If the correction pushes the wrong way,
// set -1. (Twist the lifted robot by hand while driving forward and check it matches 'l'.)
#define IMU_YAW_SIGN 1

// --- I2C / MPU6050 ---
#define IMU_SDA 8
#define IMU_SCL 9

// --- PERIPHERALS ---
#define SERVO1_PWM 13
#define SERVO2_PWM 10
#define ULTRA_TRIG 11
#define ULTRA_ECHO 12

// --- UART TO RASPBERRY PI 5 ---
#define PI_RX 41
#define PI_TX 42

#endif // PINOUT_H
