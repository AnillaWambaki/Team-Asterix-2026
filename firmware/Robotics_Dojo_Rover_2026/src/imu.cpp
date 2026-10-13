#include "imu.h"
#include "pinout.h"

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

static Adafruit_MPU6050 mpu;
static bool imu_ok = false;
static ImuData data = {0, 0, 0, 0, 0, 0, 0, 0, 0};
static float gyro_bias_x = 0, gyro_bias_y = 0, gyro_bias_z = 0;
static unsigned long last_us = 0;

bool initIMU() {
    Wire.begin(IMU_SDA, IMU_SCL);
    Wire.setClock(400000);

    if (!mpu.begin(0x68, &Wire)) {
        return false;
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    // Average the gyro while stationary to remove its zero-rate bias.
    const int N = 200;
    float sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < N; i++) {
        sensors_event_t a, g, t;
        mpu.getEvent(&a, &g, &t);
        sx += g.gyro.x;
        sy += g.gyro.y;
        sz += g.gyro.z;
        delay(5);
    }
    gyro_bias_x = sx / N;
    gyro_bias_y = sy / N;
    gyro_bias_z = sz / N;

    last_us = micros();
    imu_ok = true;
    return true;
}

void updateIMU() {
    if (!imu_ok) return;
    unsigned long now = micros();
    float dt = (now - last_us) / 1e6f;
    if (dt < 0.01f) return; // 100 Hz
    last_us = now;

    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    data.ax = a.acceleration.x;
    data.ay = a.acceleration.y;
    data.az = a.acceleration.z;
    data.gx = g.gyro.x - gyro_bias_x;
    data.gy = g.gyro.y - gyro_bias_y;
    data.gz = g.gyro.z - gyro_bias_z;

    // Roll/pitch: complementary filter (gyro short-term, accel long-term).
    float acc_roll = atan2f(data.ay, data.az);
    float acc_pitch = atan2f(-data.ax, sqrtf(data.ay * data.ay + data.az * data.az));
    data.roll = 0.98f * (data.roll + data.gx * dt) + 0.02f * acc_roll;
    data.pitch = 0.98f * (data.pitch + data.gy * dt) + 0.02f * acc_pitch;

    // Yaw: gyro integration only (no magnetometer), wrapped to +/-pi.
    data.yaw += data.gz * dt;
    if (data.yaw > PI) data.yaw -= 2 * PI;
    if (data.yaw < -PI) data.yaw += 2 * PI;
}

ImuData getIMU() { return data; }

void resetIMUYaw() { data.yaw = 0; }
