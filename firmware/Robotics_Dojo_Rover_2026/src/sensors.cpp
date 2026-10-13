#include "sensors.h"
#include "pinout.h"
#include <ESP32Servo.h>

// Create dedicated servo objects
Servo hopperServo;         // Attached to MG90S
Servo ultrasonicPanServo;  // Attached to SG90

void initSensors() {
    // --- Ultrasonic Setup ---
    pinMode(ULTRA_TRIG, OUTPUT);
    pinMode(ULTRA_ECHO, INPUT); 
    
    digitalWrite(ULTRA_TRIG, LOW);

    // --- Servo Setup ---
    hopperServo.attach(SERVO1_PWM, 500, 2500);
    ultrasonicPanServo.attach(SERVO2_PWM, 500, 2500);
    
    // Initialize hopper door to closed (assuming 0 degrees is closed)
    hopperServo.write(0);
    
    // Initialize ultrasonic sensor to face dead ahead (90 degrees)
    ultrasonicPanServo.write(90);
}

void setHopperDoor(int angle) {
    hopperServo.write(constrain(angle, 0, 180));
}

void setUltrasonicPan(int angle) {
    ultrasonicPanServo.write(constrain(angle, 0, 180));
}

float getUltrasonicDistance() {
    digitalWrite(ULTRA_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRA_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRA_TRIG, LOW);

    long duration = pulseIn(ULTRA_ECHO, HIGH, 25000);

    if (duration == 0) {
        return -1.0; 
    }

    return (duration * 0.0343) / 2.0;
}