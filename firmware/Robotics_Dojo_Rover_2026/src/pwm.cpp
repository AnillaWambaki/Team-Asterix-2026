#include "pwm.h"
#include "pinout.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "This firmware needs the Arduino-ESP32 3.x core. Use the pioarduino platform in platformio.ini."
#endif

static const int RPIN[MOTOR_COUNT] = {RL_RPWM, RR_RPWM, FL_RPWM, FR_RPWM};
static const int LPIN[MOTOR_COUNT] = {RL_LPWM, RR_LPWM, FL_LPWM, FR_LPWM};

static int attach_failures = 0;
int pwmAttachFailures() { return attach_failures; }

#if PWM_SHARE_CHANNELS

// One LEDC channel per driver. active_dir says which of its two pins currently carries
// the PWM signal: +1 = RPWM, -1 = LPWM, 0 = none (both pins parked low).
static int8_t active_dir[MOTOR_COUNT] = {0, 0, 0, 0};

static void parkLow(int pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

void pwmInit() {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        parkLow(RPIN[m]);
        parkLow(LPIN[m]);
        active_dir[m] = 0;
    }
}

void pwmDrive(int m, int duty) {
    if (m < 0 || m >= MOTOR_COUNT) return;
    duty = constrain(duty, -255, 255);
    const int8_t dir = duty > 0 ? 1 : (duty < 0 ? -1 : 0);
    const uint8_t ch = PWM_CH_BASE + m;

    if (dir != active_dir[m]) {
        // Release the pin that was carrying PWM and park it low...
        if (active_dir[m] == 1) { ledcDetach(RPIN[m]); parkLow(RPIN[m]); }
        if (active_dir[m] == -1) { ledcDetach(LPIN[m]); parkLow(LPIN[m]); }
        active_dir[m] = 0;
        // ...then put the channel on the pin for the new direction.
        if (dir != 0) {
            const int pin = dir > 0 ? RPIN[m] : LPIN[m];
            if (ledcAttachChannel(pin, PWM_FREQ_HZ, 8, ch)) {
                active_dir[m] = dir;
            } else {
                attach_failures++;
                parkLow(pin);       // fail safe: motor stays off
                return;
            }
        }
    }
    if (dir != 0) ledcWriteChannel(ch, abs(duty));
}

#else  // PWM_SHARE_CHANNELS == 0: plain analogWrite on all 8 pins

void pwmInit() {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        pinMode(RPIN[m], OUTPUT);
        pinMode(LPIN[m], OUTPUT);
        analogWriteFrequency(RPIN[m], PWM_FREQ_HZ);
        analogWriteFrequency(LPIN[m], PWM_FREQ_HZ);
        analogWrite(RPIN[m], 0);
        analogWrite(LPIN[m], 0);
    }
}

void pwmDrive(int m, int duty) {
    if (m < 0 || m >= MOTOR_COUNT) return;
    duty = constrain(duty, -255, 255);
    analogWrite(RPIN[m], duty > 0 ? duty : 0);
    analogWrite(LPIN[m], duty < 0 ? -duty : 0);
}

#endif
