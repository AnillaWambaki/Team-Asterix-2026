# Rover ESP32-S3 firmware

Speaks the protocol of the Pi's `robot_2_hardware` ros2_control plugin
(`src/robot_2_hardware`), so `ros2 launch bringup asterix_bringup.launch.py`
drives the motors through `diff_drive_controller` with no Pi-side code changes.

Protocol: ASCII lines, 115200 8N1. Commands are accepted on both the native USB
port and the GPIO UART (GPIO41 RX / GPIO42 TX); replies go back on the same port.

| Pi sends    | Meaning                                  | ESP32 replies                                              |
|-------------|------------------------------------------|------------------------------------------------------------|
| `m L R`     | wheel targets, encoder ticks per 50 ms   | -                                                          |
| `s`         | stop                                     | -                                                          |
| `r`         | zero encoders + yaw                      | -                                                          |
| `b`         | state request (polled every cycle)       | `Lticks Rticks ax ay az gx gy gz roll pitch yaw` (SI, rad) |
| `v A B`     | servos: hopper door, ultrasonic pan (deg)| -                                                          |
| `u`         | ultrasonic, latest background reading    | `<cm>` (`-1` = no echo)                                    |
| `a [cm]`    | get/set ultrasonic auto-stop distance    | `<cm> <blocked 0/1>` (`a 0` = auto-stop off)               |
| `p`         | ping                                     | `pong`                                                     |
| `k`         | ultrasonic debug (not sent by the Pi)    | `<echo edges> <echo us> <echo pin> <blocking cm>`          |

Motors stop on their own if no `m` arrives for 500 ms.

## Servos

| Servo | Pin | Angles |
|---|---|---|
| Servo 1: hopper door (MG90S) | GPIO13 | **162° = closed** (power-up position). Opens by turning **clockwise**, up to **90° = fully open** |
| Servo 2: ultrasonic pan (SG90) | GPIO10 | 90° = straight ahead (power-up position) |

Both are set together with `v <hopper> <pan>`; from ROS, publish to `/asterixbot/hopper_angle` and `/asterixbot/ultrasonic_pan`.

## Ultrasonic auto-stop

The ESP32 stops the robot by itself when something is too close in front, without waiting for the Pi.

* The HC-SR04 (Trig GPIO11, Echo GPIO12) is pinged every 60 ms. The echo is timed by a pin interrupt, so the motor control loop never blocks on it. `u` returns the latest reading at once.
* While an obstacle is closer than the stop distance (default **15 cm**, `ULTRA_STOP_CM_DEFAULT` in `pinout.h`), **forward** `m` commands are replaced by a stop. Reversing and turning on the spot still work, so Nav2 can back away. A forward command already running is cut the moment the obstacle appears.
* It releases again beyond stop distance + 3 cm (no chattering at the threshold).
* Only active while the pan servo points within 20° of straight ahead (a sideways reading says nothing about the path).
* `a <cm>` changes the distance at runtime, `a 0` turns it off. The mission tree turns it off while driving in under the loading station and back on afterwards (ROS topic `/asterixbot/ultrasonic_stop_cm`).

Check it without moving the robot (stop ROS first; put something 10-30 cm in front of the sensor):
```
python3 test_autostop.py
```
It trips the auto-stop, sends forward commands and checks that every motor PWM stays at 0.

If `u` always returns `-1` even with something close, run `k`: an edge count of 0 means the echo pin never goes high, i.e. a wiring/power problem (HC-SR04 needs 5 V; Echo is 5 V and needs a divider to GPIO12; Trig/Echo swapped).

## Building and flashing on the Pi

The apt `platformio` on Ubuntu 24.04 is broken (`'PlatformioCLI' object has no attribute 'resultcallback'`). Use the copy in a user venv instead:
```
python3 -m venv ~/.pio-venv && ~/.pio-venv/bin/pip install platformio   # once
cd ~/RDJ-2026/firmware/Robotics_Dojo_Rover_2026
~/.pio-venv/bin/pio run -t upload --upload-port /dev/ttyACM0
```
Stop any ROS launch first - it holds the serial port. The first build downloads ~2.5 GB of ESP32 tools (~15 min on the SD card); later builds take seconds.

## Wiring the Pi link (pick one)
* **USB:** ESP32-S3 USB port -> Pi USB. Shows up as `/dev/ttyACM0`.
* **UART:** ESP32 GPIO42 (TX) -> Pi RXD (GPIO15), ESP32 GPIO41 (RX) -> Pi TXD
  (GPIO14), GND <-> GND (both 3.3 V logic). Enable the Pi UART
  (`sudo raspi-config` -> Interface -> Serial: login shell NO, hardware YES);
  device is `/dev/ttyAMA0`.

The ROS plugin opens `/dev/ttyUSB_ESP32` (set in `src/description/urdf/ros2_control.xacro`).
Create that name once on the Pi with the udev rule in this repo:
```
sudo cp ~/RDJ-2026/firmware/udev/99-asterixbot-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
ls -l /dev/ttyUSB_ESP32          # -> ttyACM0 (replug the board if it is missing)
```
If you still have the old `ttyUSB_ARDUINO` rule from the Arduino days, remove it:
`grep -l ttyUSB_ARDUINO /etc/udev/rules.d/*` and delete those lines.

## Test without ROS
```
python3 -m serial.tools.miniterm /dev/ttyACM0 115200
p            -> pong
b            -> 11 numbers
m 20 20      -> wheels spin (ticks per 50 ms); stops after 0.5 s unless resent
```

## 4-driver hardware (current)

One BTS7960 per motor. Rear motors (110 rpm) have encoders; front motors (200 rpm) do not.
Pins are in `include/pinout.h`: RL 4/5, RR 6/7, FL 1/2, FR 21/38 (GPIO35-37 are used by the
octal PSRAM on the N8R8 module and must not be used), encoders L 15/16, R 17/18.

Front/rear speed matching: both rear wheels run a closed-loop velocity PID on their
encoders; each front motor's PWM = the rear motor's PWM on the same side x `FRONT_SCALE_L/R`
(default 0.55 = 110/200). Tune the scale with `tools/rover_setup.py fcal`.

Build needs the pioarduino platform (Arduino-ESP32 core 3.x) - see `platformio.ini`.

## Commissioning commands (in addition to the protocol above)

| Cmd | Meaning |
|---|---|
| `w <i> <pwm>` | raw-drive one motor (0=RL 1=RR 2=FL 3=FR), PWM -255..255; stops 0.5 s after the last `w` |
| `x [a b c d]` | get/set motor polarity flags |
| `e [l r]` | get/set encoder polarity flags |
| `f [l r]` | get/set front scale |
| `g` | `pwmRL pwmRR pwmFL pwmFR scaleL scaleR attachFailures` |

## Laptop tools (`firmware/tools/`, need `sudo apt install python3-serial`)

- `rover_setup.py bench` - guided motor/encoder polarity test (wheels off the ground)
- `rover_setup.py fcal` - guided front-scale calibration
- `rover_teleop.py` - arrow-key driving (SPACE stop, +/- speed, [ ] front scale, m mode)
- `test_rover_tools.py` - self-tests, no robot needed
