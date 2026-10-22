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

Motors stop on their own if no `m` arrives for 500 ms.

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
