#include "sensors.h"
#include "pinout.h"
#include <ESP32Servo.h>

// Create dedicated servo objects
Servo hopperServo;         // Attached to MG90S
Servo ultrasonicPanServo;  // Attached to SG90

static int pan_angle = 90;

// --- Ultrasonic, interrupt-timed ---
static volatile unsigned long echo_rise_us = 0;
static volatile unsigned long echo_width_us = 0;
static volatile bool echo_done = false;
static unsigned long last_ping_ms = 0;
static bool waiting_echo = false;
static float distance_cm = -1.0f;
static float stop_cm = ULTRA_STOP_CM_DEFAULT;
static bool blocked = false;

static volatile unsigned long echo_edges = 0;

static void IRAM_ATTR onEcho() {
    echo_edges = echo_edges + 1;
    if (digitalRead(ULTRA_ECHO)) {
        echo_rise_us = micros();
    } else {
        echo_width_us = micros() - echo_rise_us;
        echo_done = true;
    }
}

void initSensors() {
    // --- Ultrasonic Setup ---
    pinMode(ULTRA_TRIG, OUTPUT);
    pinMode(ULTRA_ECHO, INPUT);

    digitalWrite(ULTRA_TRIG, LOW);
    attachInterrupt(digitalPinToInterrupt(ULTRA_ECHO), onEcho, CHANGE);

    // --- Servo Setup ---
    hopperServo.attach(SERVO1_PWM, 500, 2500);
    ultrasonicPanServo.attach(SERVO2_PWM, 500, 2500);

    // Hopper door starts closed
    hopperServo.write(162);   // closed

    // Initialize ultrasonic sensor to face dead ahead (90 degrees)
    ultrasonicPanServo.write(90);
}

void setHopperDoor(int angle) {
    hopperServo.write(constrain(angle, 0, 180));
}


void setUltrasonicPan(int angle) {
    pan_angle = constrain(angle, 0, 180);
    ultrasonicPanServo.write(pan_angle);
}

void updateUltrasonic() {
    unsigned long now = millis();

    if (waiting_echo && echo_done) {
        waiting_echo = false;
        // echo pulse longer than 25 ms = nothing in range
        distance_cm = echo_width_us > 25000 ? -1.0f : echo_width_us * 0.0343f / 2.0f;
    }
    if (now - last_ping_ms < ULTRA_PERIOD_MS) {
        return;
    }
    if (waiting_echo) {
        distance_cm = -1.0f;          // no echo since the last ping
    }

    // auto-stop state from the reading of the previous ping
    bool ahead = abs(pan_angle - 90) <= ULTRA_AHEAD_DEG;
    if (stop_cm <= 0.0f || !ahead || distance_cm < 0.0f) {
        blocked = false;
    } else if (distance_cm < stop_cm) {
        blocked = true;
    } else if (distance_cm > stop_cm + ULTRA_RELEASE_CM) {
        blocked = false;
    }

    last_ping_ms = now;
    echo_done = false;
    waiting_echo = true;
    digitalWrite(ULTRA_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRA_TRIG, LOW);
}

float getUltrasonicDistance() {
    return distance_cm;
}

void getUltrasonicDebug(unsigned long &edges, unsigned long &width_us, int &echo_level,
                        float &blocking_cm) {
    edges = echo_edges;
    width_us = echo_width_us;
    echo_level = digitalRead(ULTRA_ECHO);
    // the old blocking measurement, for comparison (interrupt still counts its edges)
    while (millis() - last_ping_ms < ULTRA_PERIOD_MS) {}
    digitalWrite(ULTRA_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRA_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRA_TRIG, LOW);
    long d = pulseIn(ULTRA_ECHO, HIGH, 25000);
    blocking_cm = d == 0 ? -1.0f : d * 0.0343f / 2.0f;
    last_ping_ms = millis();
    waiting_echo = false;
}

bool ultrasonicBlocked() {
    return blocked;
}

void setUltrasonicStopDistance(float cm) {
    stop_cm = cm > 0.0f ? cm : 0.0f;
    if (stop_cm == 0.0f) blocked = false;
}

float getUltrasonicStopDistance() {
    return stop_cm;
}
