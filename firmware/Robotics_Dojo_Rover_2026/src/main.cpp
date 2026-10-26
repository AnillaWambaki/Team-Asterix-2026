#include <Arduino.h>
#include <stdio.h>
#include "pinout.h"
#include "motors.h"
#include "encoders.h"
#include "imu.h"
#include "sensors.h"
#include "comms.h"
#include "pwm.h"

// ==========================================================================
// Pi <-> ESP32 protocol (newline-terminated ASCII, 115200 8N1).
// This is what robot_2_hardware (the ros2_control plugin) speaks.
//
//   Pi -> ESP32                       ESP32 -> Pi
//   m <L> <R>   wheel speed targets   (no reply)
//               in ticks per 50 ms
//   s           stop motors           (no reply)
//   r           zero encoders + yaw   (no reply)
//   b           request state         "<Lticks> <Rticks> <ax> <ay> <az>
//                                       <gx> <gy> <gz> <roll> <pitch> <yaw>"
//   v <a> <b>   servos: hopper door,  (no reply)
//               ultrasonic pan (deg)
//   u           ultrasonic distance   "<cm>"  (-1 = no echo; latest background reading)
//   a [cm]      auto-stop distance    "<cm> <blocked>"  (0 = off). While blocked,
//               forward 'm' commands become a stop (reverse / spin still allowed).
//   p           ping                  "pong"
//   k           ultrasonic debug      "<echo edges> <echo us> <echo pin> <blocking cm>"
//               (blocks up to ~85 ms - diagnostics only, the Pi never sends it)
//   d           motor debug           "<pwmL> <pwmR> <pwm-per-tick> <fault> <holdActive> <yawErr> <trim> <holdLatched>"
//   h <0|1>     heading hold off/on   (no reply)
//
// Commissioning / tuning commands (the Pi never sends these; used by
// firmware/tools/rover_setup.py and rover_teleop.py):
//   w <i> <pwm> raw PWM on ONE motor, i = 0 RL, 1 RR, 2 FL, 3 FR (no reply).
//               Open loop, stops 0.5 s after the last 'w'.
//   x [a b c d] motor polarity RL RR FL FR (0/1). With 4 numbers: set. Always
//               replies "<RL> <RR> <FL> <FR>" (current values).
//   e [l r]     encoder polarity left right (0/1). With 2 numbers: set. Replies "<l> <r>".
//   f [l r]     front PWM scale left right (front PWM = rear PWM * scale). With 2
//               numbers: set. Replies "<l> <r>".
//   g           outputs               "<pwmRL> <pwmRR> <pwmFL> <pwmFR> <scaleL> <scaleR> <pwmAttachFailures>"
//
// Do not Serial.print anything else - the Pi parses every line it receives.
// ==========================================================================

// Last 'm' targets, so the auto-stop can also cut a forward command that is
// already running when the obstacle appears.
static float cmd_left = 0, cmd_right = 0;

// Forward = the robot's centre moves ahead. Pure spins (L = -R) and reverse pass.
static bool isForward(float l, float r) {
    return l + r > 0.0f;
}

static void applyDrive(float l, float r) {
    if (ultrasonicBlocked() && isForward(l, r)) {
        l = r = 0.0f;
    }
#if SWAP_SIDES
    setTargetTicks(r, l);
#else
    setTargetTicks(l, r);
#endif
}

static void handleCommand(const char *line, Stream *reply) {
    float a = 0, b = 0;
    switch (line[0]) {
        case 'm':
            if (sscanf(line + 1, "%f %f", &a, &b) == 2) {
                cmd_left = a;
                cmd_right = b;
                applyDrive(a, b);
            }
            break;

        case 'a': {                     // a [cm]: ultrasonic auto-stop distance
            if (sscanf(line + 1, "%f", &a) == 1) setUltrasonicStopDistance(a);
            char out[32];
            snprintf(out, sizeof(out), "%.1f %d", getUltrasonicStopDistance(),
                     ultrasonicBlocked() ? 1 : 0);
            reply->println(out);
            break;
        }

        case 's':
            cmd_left = cmd_right = 0;
            stopMotors();
            break;

        case 'r':
            resetEncoders();
            resetPID();
            resetIMUYaw();
            break;

        case 'b': {
            ImuData d = getIMU();
            char out[200];
            snprintf(out, sizeof(out),
                     "%ld %ld %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %.4f",
#if SWAP_SIDES
                     getRightTicksReported(), getLeftTicks(),
#else
                     getLeftTicks(), getRightTicksReported(),
#endif
                     d.ax, d.ay, d.az, d.gx, d.gy, d.gz,
                     d.roll, d.pitch, d.yaw);
            reply->println(out);
            break;
        }

        case 'v':
            if (sscanf(line + 1, "%f %f", &a, &b) == 2) {
                setHopperDoor((int)a);
                setUltrasonicPan((int)b);
            }
            break;

        case 'u':
            reply->println(getUltrasonicDistance(), 1);
            break;

        case 'p':
            reply->println("pong");
            break;

        case 'k': {                     // ultrasonic debug
            unsigned long edges, width; int level; float cm;
            getUltrasonicDebug(edges, width, level, cm);
            char out[64];
            snprintf(out, sizeof(out), "%lu %lu %d %.1f", edges, width, level, cm);
            reply->println(out);
            break;
        }

        case 'h':                       // h 0 / h 1: heading hold off / on
            if (sscanf(line + 1, "%f", &a) == 1) setHeadingHold(a != 0);
            break;

        case 'd': {
            int lp, rp; float ratio; bool fault;
            getMotorDebug(lp, rp, ratio, fault);
            bool hh, latched; float herr, trim;
            getHeadingDebug(hh, herr, trim, latched);
            char out[120];
            snprintf(out, sizeof(out), "%d %d %.3f %d %d %.3f %.2f %d", lp, rp, ratio, fault ? 1 : 0,
                     hh ? 1 : 0, herr, trim, latched ? 1 : 0);
            reply->println(out);
            break;
        }

        case 'w': {                     // w <motor> <pwm>: raw bench drive of one motor
            int idx = 0, pwm = 0;
            if (sscanf(line + 1, "%d %d", &idx, &pwm) == 2) setRawMotor(idx, pwm);
            break;
        }

        case 'x': {                     // x [RL RR FL FR]: motor polarity
            int v[4];
            if (sscanf(line + 1, "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]) == 4) {
                for (int i = 0; i < 4; i++) setMotorInvert(i, v[i] != 0);
            }
            char out[40];
            snprintf(out, sizeof(out), "%d %d %d %d", getMotorInvert(0) ? 1 : 0, getMotorInvert(1) ? 1 : 0,
                     getMotorInvert(2) ? 1 : 0, getMotorInvert(3) ? 1 : 0);
            reply->println(out);
            break;
        }

        case 'e': {                     // e [l r]: encoder polarity
            int l = 0, r = 0;
            if (sscanf(line + 1, "%d %d", &l, &r) == 2) setEncoderInvert(l != 0, r != 0);
            bool il, ir;
            getEncoderInvert(il, ir);
            char out[20];
            snprintf(out, sizeof(out), "%d %d", il ? 1 : 0, ir ? 1 : 0);
            reply->println(out);
            break;
        }

        case 'f': {                     // f [l r]: front PWM scale
            if (sscanf(line + 1, "%f %f", &a, &b) == 2) setFrontScale(a, b);
            float fl, fr;
            getFrontScale(fl, fr);
            char out[40];
            snprintf(out, sizeof(out), "%.3f %.3f", fl, fr);
            reply->println(out);
            break;
        }

        case 'g': {                     // g: output PWMs, front scales, PWM attach failures
            int o[4];
            getOutputPwm(o);
            float fl, fr;
            getFrontScale(fl, fr);
            char out[80];
            snprintf(out, sizeof(out), "%d %d %d %d %.3f %.3f %d", o[0], o[1], o[2], o[3], fl, fr,
                     pwmAttachFailures());
            reply->println(out);
            break;
        }
    }
}

void setup() {
    initMotors();   // motors off first
    initEncoders();
    initSensors();
    initComms();
    initIMU();      // if the IMU is missing, 'b' just reports zeros for it
}

void loop() {
    updateUltrasonic();
    {
        // obstacle appeared under a running forward command: stop now,
        // don't wait for the Pi's next 'm'
        static bool was_blocked = false;
        bool blocked = ultrasonicBlocked();
        if (blocked && !was_blocked && isForward(cmd_left, cmd_right)) {
            applyDrive(cmd_left, cmd_right);
        }
        was_blocked = blocked;
    }
    updateIMU();
    {
        ImuData imu = getIMU();
        setHeadingState(imu.yaw, imu.gz);
    }
    updatePID();

    char line[96];
    Stream *from = nullptr;
    while (pollCommand(line, sizeof(line), from)) {
        handleCommand(line, from);
    }
}