#include "encoders.h"
#include "pinout.h"

// volatile informs the compiler that these variables change outside
// the main thread (inside hardware interrupt routines)
static volatile long left_tick_count = 0;
static volatile long right_tick_count = 0;

// Tick-direction flips (see LEFT_ENC_INVERT / RIGHT_ENC_INVERT in pinout.h)
static volatile bool left_invert = LEFT_ENC_INVERT;
static volatile bool right_invert = RIGHT_ENC_INVERT;

// Interrupt Service Routines (ISRs) stored in IRAM for high-speed execution.
// Rising edge of A; the level of B gives the direction.
void IRAM_ATTR leftEncoderISR() {
    const bool fwd = (digitalRead(L_ENC_B) == LOW) != left_invert;
    if (fwd) {
        left_tick_count = left_tick_count + 1;
    } else {
        left_tick_count = left_tick_count - 1;
    }
}

void IRAM_ATTR rightEncoderISR() {
    const bool fwd = (digitalRead(R_ENC_B) == LOW) != right_invert;
    if (fwd) {
        right_tick_count = right_tick_count + 1;
    } else {
        right_tick_count = right_tick_count - 1;
    }
}

void initEncoders() {
    pinMode(L_ENC_A, INPUT_PULLUP);
    pinMode(L_ENC_B, INPUT_PULLUP);
    pinMode(R_ENC_A, INPUT_PULLUP);
    pinMode(R_ENC_B, INPUT_PULLUP);

    // Trigger on rising edge (transition from LOW to HIGH)
    attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftEncoderISR, RISING);
    attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightEncoderISR, RISING);

    resetEncoders();
}

long getLeftTicks() {
    // Temporarily pause interrupts while reading 32-bit variable to avoid race conditions
    noInterrupts();
    long ticks = left_tick_count;
    interrupts();
    return ticks;
}

long getRightTicks() {
    noInterrupts();
    long ticks = right_tick_count;
    interrupts();
    return ticks;
}

void resetEncoders() {
    noInterrupts();
    left_tick_count = 0;
    right_tick_count = 0;
    interrupts();
}

void setEncoderInvert(bool left, bool right) {
    left_invert = left;
    right_invert = right;
}

void getEncoderInvert(bool &left, bool &right) {
    left = left_invert;
    right = right_invert;
}
