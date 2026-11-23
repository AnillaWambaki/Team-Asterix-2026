# Rover ESP32-S3 firmware

Speaks the protocol of the Pi's `robot_2_hardware` ros2_control plugin
(`src/robot_2_hardware`), so `ros2 launch bringup asterixbot_bringup.launch.py`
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
| `u`         | ultrasonic                               | `<cm>`                                                     |
| `p`         | ping                                     | `pong`                                                     |
| `d`         | motor debug                              | `pwmRL pwmRR pwmFL pwmFR frontScale fault hold yawErr trim latched` |
| `h 0/1`     | heading hold off / on                    | -                                                          |
| `f S`       | front PWM = rear PWM * S (bench tuning)  | -                                                          |

Motors stop on their own if no `m` arrives for 500 ms.

## Motors
Each of the four motors has its own BTS7960, driven by the ESP32's MCPWM peripheral
(LEDC is left to the two servos). Pins and polarity flags are in `include/pinout.h`.

| Motor       | RPWM | LPWM | Encoder (C1/C2) | Control                        |
|-------------|------|------|-----------------|--------------------------------|
| Rear left   | 4    | 5    | 15 / 16         | velocity PID, 110 rpm          |
| Rear right  | 6    | 7    | 17 / 18         | velocity PID, 110 rpm          |
| Front left  | 1    | 2    | -               | rear-left PWM * front scale    |
| Front right | 21   | 38   | -               | rear-right PWM * front scale   |

The front motors are 200 rpm, so they get `FRONT_PWM_SCALE` (0.55 = 110/200) of their
side's rear PWM. Tune it with `f <scale>` on the ground and copy the value into
`pinout.h`. Bench checks after rewiring, wheels in the air:
1. `m 10 0` then `m 0 10`: both wheels on that side turn forward (toward the
   ultrasonic sensor). Fix a wrong one with its `*_MOTOR_INVERT` flag.
2. `b` while turning a rear wheel forward by hand: its ticks go up. If not, flip
   `LEFT_ENC_INVERT` / `RIGHT_ENC_INVERT`. (A wheel that spins the wrong way is cut
   after 0.3 s and `d` shows `fault` 1.)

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
