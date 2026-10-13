# Rover ESP32-S3 firmware

Speaks the protocol of the Pi's `robot_2_hardware` ros2_control plugin
(`src/robot_2_hardware`), so `ros2 launch bringup zingira_bringup.launch.py`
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

Point `device` in `src/description/urdf/ros2_control.xacro` at it, or create the
`/dev/ttyUSB_ARDUINO` symlink the xacro already uses:
`/etc/udev/rules.d/99-rover.rules`
`SUBSYSTEM=="tty", ATTRS{idVendor}=="303a", SYMLINK+="ttyUSB_ARDUINO"`
(then `sudo udevadm control --reload && sudo udevadm trigger`).

## Test without ROS
```
python3 -m serial.tools.miniterm /dev/ttyACM0 115200
p            -> pong
b            -> 11 numbers
m 20 20      -> wheels spin (ticks per 50 ms); stops after 0.5 s unless resent
```
