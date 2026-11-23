#include <Arduino.h>
#include <stdio.h>
#include "pinout.h"
#include "motors.h"
#include "encoders.h"
#include "imu.h"
#include "sensors.h"
#include "comms.h"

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
//   u           ultrasonic distance   "<cm>"  (-1 = no echo)
//   p           ping                  "pong"
//   d           motor debug           "<pwmRL> <pwmRR> <pwmFL> <pwmFR> <frontScale> <fault>
//                                       <holdActive> <yawErr> <trim> <holdLatched>"
//   h <0|1>     heading hold off/on   (no reply)
//   f <scale>   front PWM = rear PWM  (no reply; bench tuning, lost on reset)
//               * scale
//
// Do not Serial.print anything else - the Pi parses every line it receives.
// ==========================================================================

static void handleCommand(const char *line, Stream *reply) {
    float a = 0, b = 0;
    switch (line[0]) {
        case 'm':
            if (sscanf(line + 1, "%f %f", &a, &b) == 2) {
#if SWAP_SIDES
                setTargetTicks(b, a);
#else
                setTargetTicks(a, b);
#endif
            }
            break;

        case 's':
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
                     getRightTicks(), getLeftTicks(),
#else
                     getLeftTicks(), getRightTicks(),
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

        case 'h':                       // h 0 / h 1: heading hold off / on
            if (sscanf(line + 1, "%f", &a) == 1) setHeadingHold(a != 0);
            break;

        case 'f':                       // f 0.55: front/rear PWM ratio
            if (sscanf(line + 1, "%f", &a) == 1) setFrontScale(a);
            break;

        case 'd': {
            int rl, rr, fl, fr; float scale; bool fault;
            getMotorDebug(rl, rr, fl, fr, scale, fault);
            bool hh, latched; float herr, trim;
            getHeadingDebug(hh, herr, trim, latched);
            char out[120];
            snprintf(out, sizeof(out), "%d %d %d %d %.3f %d %d %.3f %.2f %d", rl, rr, fl, fr, scale, fault ? 1 : 0,
                     hh ? 1 : 0, herr, trim, latched ? 1 : 0);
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