#include "encoders.h"
#include "pinout.h"

// volatile informs the compiler that these variables change outside 
// the main thread (inside hardware interrupt routines)
static volatile long left_tick_count = 0;
static volatile long right_tick_count = 0;

// Interrupt Service Routines (ISRs) stored in IRAM for high-speed execution
void IRAM_ATTR leftEncoderISR() {
    int b_val = digitalRead(L_ENC_B);
    if ((b_val == LOW) != LEFT_ENC_INVERT) {
        left_tick_count++;
    } else {
        left_tick_count--;
    }
}

void IRAM_ATTR rightEncoderISR() {
    int b_val = digitalRead(R_ENC_B);
    // RIGHT_ENC_INVERT (pinout.h) flips the direction if the motor is mounted mirrored
    if ((b_val == LOW) != RIGHT_ENC_INVERT) {
        right_tick_count++;
    } else {
        right_tick_count--;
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