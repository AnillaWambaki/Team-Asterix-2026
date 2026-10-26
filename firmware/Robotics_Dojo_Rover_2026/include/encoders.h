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

// Flip the tick direction of an encoder at runtime (starts at LEFT_ENC_INVERT /
// RIGHT_ENC_INVERT from pinout.h). Used by the bench tool so no reflash is needed.
void setEncoderInvert(bool left, bool right);
void getEncoderInvert(bool &left, bool &right);

#endif // ENCODERS_H
