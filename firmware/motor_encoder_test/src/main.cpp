// Motor + encoder bench test for the Robotics Dojo 2026 rover (ESP32-S3).
//
// Pins match Robotics_Dojo_Rover_2026/include/pinout.h. Type commands in the
// serial monitor (115200, newline):
//
//   l 80     left side PWM  (-180..180, minus = reverse)
//   r 80     right side PWM
//   b 80     both sides
//   f 0.55   front PWM = rear PWM * this (front motors are 200 rpm, rear 110 rpm)
//   s        stop all
//   z        zero both encoder counts
//
// Every motor has its own BTS7960. The PWM shown is the rear (encoded) motor's; the
// front motor on the same side gets it times the front scale.
//
// Prints counts 5x a second. Motors stop by themselves 3 s after the last
// command (watchdog), so a lost serial link can't leave the wheels running.
// Keep the wheels OFF THE GROUND while testing.

#include <Arduino.h>

// --- BTS7960 drivers (same as pinout.h) ---
// Rear axle (110 rpm encoded motors)
#define RL_RPWM 4
#define RL_LPWM 5
#define RR_RPWM 6
#define RR_LPWM 7
// Front axle (200 rpm plain motors)
#define FL_RPWM 1
#define FL_LPWM 2
#define FR_RPWM 21
#define FR_LPWM 38
// --- encoders (on the rear motors) ---
#define L_ENC_A 15
#define L_ENC_B 16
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
float front_scale = 0.55f;
unsigned long last_cmd_ms = 0, last_print_ms = 0;
long last_l = 0, last_r = 0;

void drive(int rpwm_pin, int lpwm_pin, int pwm) {
  pwm = constrain(pwm, -PWM_LIMIT, PWM_LIMIT);
  analogWrite(rpwm_pin, pwm > 0 ? pwm : 0);
  analogWrite(lpwm_pin, pwm < 0 ? -pwm : 0);
}

// Motor polarity is NOT corrected here (pinout.h's *_MOTOR_INVERT flags are), so a
// side whose front and rear wheels fight each other has one motor wired reversed.
void apply() {
  drive(RL_RPWM, RL_LPWM, left_pwm);
  drive(RR_RPWM, RR_LPWM, right_pwm);
  drive(FL_RPWM, FL_LPWM, lroundf(left_pwm * front_scale));
  drive(FR_RPWM, FR_LPWM, lroundf(right_pwm * front_scale));
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  int motor_pins[] = {RL_RPWM, RL_LPWM, RR_RPWM, RR_LPWM, FL_RPWM, FL_LPWM, FR_RPWM, FR_LPWM};
  for (int p : motor_pins) pinMode(p, OUTPUT);
  analogWriteFrequency(5000);
  apply();
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightISR, RISING);
  Serial.println("\n=== Rover motor/encoder test ===");
  Serial.println("Commands: l <pwm> | r <pwm> | b <pwm> | f <scale> | s | z   (pwm -180..180)");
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
      else if (c == 'f') front_scale = constrain(line.substring(1).toFloat(), 0.0f, 1.0f);
      else if (c == 's') left_pwm = right_pwm = 0;
      else if (c == 'z') { noInterrupts(); left_ticks = right_ticks = 0; interrupts(); last_l = last_r = 0; }
      else Serial.println("? use l/r/b <pwm>, f <scale>, s, z");
      left_pwm = constrain(left_pwm, -PWM_LIMIT, PWM_LIMIT);
      right_pwm = constrain(right_pwm, -PWM_LIMIT, PWM_LIMIT);
      apply();
      last_cmd_ms = millis();
      Serial.printf(">> left pwm %d, right pwm %d, front scale %.2f\n", left_pwm, right_pwm, front_scale);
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
