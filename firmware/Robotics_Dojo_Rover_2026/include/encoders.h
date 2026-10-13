#ifndef ENCODERS_H
#define ENCODERS_H

#include <Arduino.h>

// Initializes interrupt pins and resets tick counters
void initEncoders();

// Thread-safe accessors to retrieve current tick counts
long getLeftTicks();
long getRightTicks();

// Reset ticks (useful when zeroing odometry at robot start)
void resetEncoders();

#endif // ENCODERS_H