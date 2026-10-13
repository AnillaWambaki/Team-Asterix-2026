// Motor + encoder bench test for the Robotics Dojo 2026 rover (ESP32-S3).
//
// Pins match Robotics_Dojo_Rover_2026/include/pinout.h. Type commands in the
// serial monitor (115200, newline):
//
//   l 80     left motor PWM  (-180..180, minus = reverse)
//   r 80     right motor PWM
//   b 80     both motors
//   s        stop both
//   z        zero both encoder counts
//
// Prints counts 5x a second. Motors stop by themselves 3 s after the last
// command (watchdog), so a lost serial link can't leave the wheels running.
// Keep the wheels OFF THE GROUND while testing.

#include <Arduino.h>

// --- BTS7960 drivers (same as pinout.h) ---
#define L_RPWM 4
#define L_LPWM 5
#define R_RPWM 6
#define R_LPWM 7
// --- encoders --- (left on GPIO47/48 as wired; see pinout.h note on GPIO48)
#define L_ENC_A 47
#define L_ENC_B 48
#define R_ENC_A 17
#define R_ENC_B 18

// 4S pack = up to 16.8 V; 12 V motors -> 12/16.8*255 = 182. Stay below it.
const int PWM_LIMIT = 180;
const unsigned long WATCHDOG_MS = 3000;

volatile long left_ticks = 0;
volatile long right_ticks = 0;

// Same counting as the main firmware (rising edge of A, direction from B),
// so the ticks/rev you measure here is the number the firmware needs.
void IRAM_ATTR leftISR()  { if (digitalRead(L_ENC_B) == LOW) left_ticks++;  else left_ticks--; }
void IRAM_ATTR rightISR() { if (digitalRead(R_ENC_B) == LOW) right_ticks++; else right_ticks--; }

int left_pwm = 0, right_pwm = 0;
unsigned long last_cmd_ms = 0, last_print_ms = 0;
long last_l = 0, last_r = 0;

void drive(int rpwm_pin, int lpwm_pin, int pwm) {
  pwm = constrain(pwm, -PWM_LIMIT, PWM_LIMIT);
  analogWrite(rpwm_pin, pwm > 0 ? pwm : 0);
  analogWrite(lpwm_pin, pwm < 0 ? -pwm : 0);
}

void apply() {
  drive(L_RPWM, L_LPWM, left_pwm);
  drive(R_RPWM, R_LPWM, right_pwm);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(L_RPWM, OUTPUT); pinMode(L_LPWM, OUTPUT);
  pinMode(R_RPWM, OUTPUT); pinMode(R_LPWM, OUTPUT);
  analogWriteFrequency(5000);
  apply();
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightISR, RISING);
  Serial.println("\n=== Rover motor/encoder test ===");
  Serial.println("Commands: l <pwm> | r <pwm> | b <pwm> | s | z   (pwm -180..180)");
  Serial.println("Wheels off the ground!");
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length()) {
      char c = tolower(line[0]);
      int v = line.length() > 1 ? line.substring(1).toInt() : 0;
      if (c == 'l') left_pwm = v;
      else if (c == 'r') right_pwm = v;
      else if (c == 'b') left_pwm = right_pwm = v;
      else if (c == 's') left_pwm = right_pwm = 0;
      else if (c == 'z') { noInterrupts(); left_ticks = right_ticks = 0; interrupts(); last_l = last_r = 0; }
      else Serial.println("? use l/r/b <pwm>, s, z");
      left_pwm = constrain(left_pwm, -PWM_LIMIT, PWM_LIMIT);
      right_pwm = constrain(right_pwm, -PWM_LIMIT, PWM_LIMIT);
      apply();
      last_cmd_ms = millis();
      Serial.printf(">> left pwm %d, right pwm %d\n", left_pwm, right_pwm);
    }
  }

  if ((left_pwm || right_pwm) && millis() - last_cmd_ms > WATCHDOG_MS) {
    left_pwm = right_pwm = 0;
    apply();
    Serial.println(">> watchdog: no command for 3 s, motors stopped (resend to keep running)");
  }

  if (millis() - last_print_ms >= 200) {
    noInterrupts(); long l = left_ticks, r = right_ticks; interrupts();
    float dt = (millis() - last_print_ms) / 1000.0;
    last_print_ms = millis();
    Serial.printf("L pwm %4d ticks %8ld (%6.0f t/s) A=%d B=%d | R pwm %4d ticks %8ld (%6.0f t/s) A=%d B=%d\n",
                  left_pwm, l, (l - last_l) / dt, digitalRead(L_ENC_A), digitalRead(L_ENC_B),
                  right_pwm, r, (r - last_r) / dt, digitalRead(R_ENC_A), digitalRead(R_ENC_B));
    last_l = l; last_r = r;
  }
}
