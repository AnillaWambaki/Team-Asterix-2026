#ifndef PINOUT_H
#define PINOUT_H

// ==========================================================================
// 4 INDEPENDENT BTS7960 MOTOR DRIVERS - one driver per motor
//
//   Rear axle  : 110 rpm motors WITH encoders (closed loop, set the speed)
//   Front axle : 200 rpm motors, NO encoders  (follow the rear motors)
//
// Board: Freenove ESP32-S3 WROOM N8R8. Its octal PSRAM uses GPIO35/36/37, so
// those pins can NOT drive a motor driver - the front drivers use 1, 2, 21, 38.
// ==========================================================================

// --- Rear axle (110 rpm, encoded) ---
#define RL_RPWM 4
#define RL_LPWM 5
#define RR_RPWM 6
#define RR_LPWM 7

// --- Front axle (200 rpm, no encoder) ---
#define FL_RPWM 21
#define FL_LPWM 38
#define FR_RPWM 1
#define FR_LPWM 2

// --- ENCODERS (mounted on the two rear 110 rpm motors) ---
#define L_ENC_A 15
#define L_ENC_B 16
#define R_ENC_A 17
#define R_ENC_B 18

// --- FRONT AXLE SPEED MATCHING ---
// The front motors have no encoder, so their speed cannot be measured. Each front
// motor is driven with the PWM its own side's REAR motor is using, times this scale:
//     front PWM = rear PWM * FRONT_SCALE
// Speed is proportional to average voltage, so for equal wheel speed
//     FRONT_SCALE = 110 rpm / 200 rpm = 0.55   (no-load starting value)
// Tune it per side with "python3 firmware/tools/rover_setup.py fcal", or live with
// the 'f' serial command, then paste the final numbers here.
#define FRONT_SCALE_L 0.61f //0.292f
#define FRONT_SCALE_R 0.61f //0.274f
#define FRONT_PWM_OFFSET 9

// --- MOTOR POLARITY (1 = swap the drive direction of that motor) ---
// Goal: a POSITIVE command turns every wheel toward the FRONT of the robot (the end
// with the ultrasonic sensor). These are STARTING GUESSES carried over from the old
// two-driver wiring - verify each motor with "python3 firmware/tools/rover_setup.py bench".
#define RL_MOTOR_INVERT 1
#define RR_MOTOR_INVERT 0
#define FL_MOTOR_INVERT 0
#define FR_MOTOR_INVERT 1

// --- ENCODER POLARITY (1 = flip the tick direction) ---
// Goal: ticks go UP when the robot drives forward. Also verified by the bench tool.
#define LEFT_ENC_INVERT 1
#define RIGHT_ENC_INVERT 0

// Whether to swap the Pi's left/right wheel commands. Left over from the old layout
// (where only one side had encoders). Leave off.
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

// --- PWM GENERATION ---
// The ESP32-S3 has only 8 hardware PWM channels, and the two servos need some of them.
// With 4 drivers (8 direction pins) analogWrite() on every pin would use all 8 and leave
// none for the servos. So by default each driver gets ONE channel that is moved between
// its RPWM and LPWM pin when the direction changes (the other pin is held low).
// Set PWM_SHARE_CHANNELS to 0 for plain analogWrite() on all 8 pins (then the servos
// will probably not work).
#ifndef PWM_SHARE_CHANNELS
#define PWM_SHARE_CHANNELS 1
#endif
#define PWM_FREQ_HZ 5000
// First LEDC channel used by the motors (they use PWM_CH_BASE .. PWM_CH_BASE+3). The
// ESP32Servo library takes channels from 0 upward, so the motors sit at the top.
#define PWM_CH_BASE 4

// --- I2C / MPU6050 ---
#define IMU_SDA 8
#define IMU_SCL 9

// --- PERIPHERALS ---
#define SERVO1_PWM 13   // hopper door (MG90S)
#define SERVO2_PWM 10   // ultrasonic pan (SG90)
#define ULTRA_TRIG 11
#define ULTRA_ECHO 12

// --- ULTRASONIC AUTO-STOP ---
// The ESP32 pings the HC-SR04 by itself every ULTRA_PERIOD_MS (echo timed by
// interrupt, so the control loop never blocks). While something is closer than
// the stop distance, FORWARD wheel commands are replaced by a stop; reversing
// and turning on the spot still work so the robot can back away.
// Only applied while the pan servo points within ULTRA_AHEAD_DEG of straight ahead.
// Change at runtime with 'a <cm>' (0 = off).
#define ULTRA_STOP_CM_DEFAULT 15.0f
#define ULTRA_RELEASE_CM 3.0f        // hysteresis: free again at stop + this
#define ULTRA_PERIOD_MS 60           // HC-SR04 needs >= 60 ms between pings
#define ULTRA_AHEAD_DEG 20

// --- UART TO RASPBERRY PI 5 ---
#define PI_RX 41
#define PI_TX 42

#endif // PINOUT_H
