#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

// Configures the ultrasonic pins and attaches the servos
void initSensors();

// Command the MG90S metal-gear hopper door (0 to 180 degrees)
void setHopperDoor(int angle);

// Command the SG90 plastic-gear ultrasonic pan mount
// (0 is full left/right, 90 is center, 180 is full right/left)
void setUltrasonicPan(int angle);

// Call every loop(): pings the HC-SR04 every ULTRA_PERIOD_MS; the echo is
// timed by an interrupt, so this never blocks.
void updateUltrasonic();

// Latest distance in centimeters, -1 = no echo (nothing within ~4 m)
float getUltrasonicDistance();

// Auto-stop: true while an obstacle is closer than the stop distance straight
// ahead (pan servo near 90 deg). Forward drive must be refused while true.
bool ultrasonicBlocked();

// Debug ('k'): echo-pin edges seen by the interrupt, last echo width, echo pin
// level now, and one old-style blocking pulseIn() reading (cm, -1 = none).
void getUltrasonicDebug(unsigned long &edges, unsigned long &width_us, int &echo_level,
                        float &blocking_cm);

// Stop distance in cm, 0 = auto-stop off
void setUltrasonicStopDistance(float cm);
float getUltrasonicStopDistance();

#endif // SENSORS_H
