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

// Triggers the HC-SR04 and returns the distance in centimeters
float getUltrasonicDistance();

#endif // SENSORS_H