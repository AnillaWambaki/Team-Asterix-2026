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