#ifndef IMU_H
#define IMU_H

#include <Arduino.h>

// SI units: m/s^2, rad/s, rad.
struct ImuData {
    float ax, ay, az;
    float gx, gy, gz;
    float roll, pitch, yaw;
};

// Initializes I2C, connects to the MPU6050, and calibrates the gyro bias.
// Keep the rover still for ~1 s at boot.
bool initIMU();

// Call every loop(). Samples at ~100 Hz and integrates the attitude.
void updateIMU();

// Latest sample (all zeros if the IMU is missing).
ImuData getIMU();

// Zero the yaw angle.
void resetIMUYaw();

#endif // IMU_H
