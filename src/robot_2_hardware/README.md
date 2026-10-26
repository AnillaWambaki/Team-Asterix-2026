# robot_2_hardware

`ros2_control` `SystemInterface` plugin that bridges ros2_control to Asterix's real
hardware: the **ESP32-S3** motor/IMU board running the firmware in
`firmware/Robotics_Dojo_Rover_2026/`, two BTS7960 motor drivers, the left wheel
encoders and an MPU6050 IMU. (The package keeps the historical name `robot_2_hardware`
and class `Robot2System`; they are not tied to any other robot.) It is only used when
`ros2_control.xacro` is built with `sim_mode:=false`; simulation uses
`gz_ros2_control/GazeboSimSystem` and does not depend on this package.

## Responsibility

- Opens and configures the serial connection to the ESP32
  (`on_configure` / `on_activate` / `on_deactivate`). Opening the port resets the
  board, so the plugin waits ~4.5 s before talking to it.
- On every controller-manager cycle:
  - `read()`: sends `b`, parses one line `Lticks Rticks ax ay az gx gy gz roll pitch yaw`
    and turns the ticks into wheel position (rad) and velocity (rad/s) for the four
    wheel joints, and the IMU values into the `imu_sensor` state interfaces.
  - `write()`: averages front/rear for each side, applies the command signs, converts
    rad/s to **ticks per PID period** and sends `m <left> <right>`.
- The ESP32's own velocity PID (50 ms period) regulates the wheels between cycles; this
  plugin only sends targets and reads state. Full command set (`m`, `s`, `r`, `b`, `v`,
  `u`, `p`, `d`, `h`) is in `firmware/Robotics_Dojo_Rover_2026/README.md` and
  `firmware/Robotics_Dojo_Rover_2026/src/main.cpp`.

## Peripherals (hopper servo, ultrasonic)

The plugin owns the only serial link to the ESP32, so it also carries the
peripheral commands. It creates these topics on its hardware component node
(set up in `on_configure`):

| Topic | Type | Direction | Serial command |
|---|---|---|---|
| `/asterixbot/hopper_angle` | `std_msgs/Float32` (deg) | in | `v <hopper> <pan>`, sent on the next `write()` |
| `/asterixbot/ultrasonic_pan` | `std_msgs/Float32` (deg, 90 = ahead) | in | same `v` command |
| `/asterixbot/ultrasonic_stop_cm` | `std_msgs/Float32` (cm, 0 = off) | in | `a <cm>` - ESP32 auto-stop distance; the reply is read and discarded |
| `/asterixbot/ultrasonic` | `sensor_msgs/Range` (m, `+inf` = nothing in range) | out | `u`, every `ultrasonic_every_n_cycles` `read()` cycles |

Hopper door: 162° = closed, opens clockwise to 90°. The ESP32 drives the
servos and does the auto-stop itself (see `firmware/Robotics_Dojo_Rover_2026/README.md`);
the Pi only sends targets. Callbacks only store the value; all serial traffic
stays in the `read()`/`write()` thread.

Hardware parameters: `ultrasonic_every_n_cycles` (default 6 = 5 Hz at the
30 Hz controller rate, 0 = don't poll), `ultrasonic_frame` (default
`ultrasonic_link`).

```bash
ros2 topic pub --once /asterixbot/hopper_angle std_msgs/Float32 "{data: 90.0}"    # open
ros2 topic pub --once /asterixbot/hopper_angle std_msgs/Float32 "{data: 162.0}"   # close
ros2 topic echo /asterixbot/ultrasonic --field range
```

## Topics

Apart from the peripheral topics above, this plugin publishes and subscribes to
nothing itself. The other topics come from the
controllers loaded on top of it (`asterix_bringup.launch.py`,
`bringup/config/my_controllers_real.yaml`):

| Topic | Published by | Notes |
|---|---|---|
| `/asterixbot/cmd_vel` | (subscribed) `diff_cont` | `TwistStamped` only (Jazzy `diff_drive_controller`). |
| `/asterixbot/wheel_odom` | `diff_cont` | Wheel odometry only; the EKF publishes the fused `/asterixbot/odom`. |
| `/asterixbot/joint_states` | `joint_broad` | |
| `/asterixbot/imu` | `imu_broad` | MPU6050 via the ESP32. |

## Hardware parameters

Set per instance in `description/urdf/ros2_control.xacro` (inside the
`<xacro:unless value="$(arg sim_mode)">` block). They are `ros2_control` *hardware*
parameters read from the URDF in `on_init()`, not a controller yaml. All have code
defaults, so the xacro only sets values that differ.

| Parameter | Default | Meaning |
|---|---|---|
| `device` | `/dev/ttyACM0` | Serial device. The xacro sets `/dev/ttyUSB_ESP32`, a udev symlink (rule in `firmware/udev/`) that stays stable whichever port the board lands on. |
| `baud_rate` | `115200` | Must match the firmware's `Serial*.begin(115200)`. |
| `timeout_ms` | `200` | Max wait for the reply to `b` before `read()` fails. |
| `encoder_ticks_per_rev` | `1980.0` | **Measure it** (turn a wheel one revolution and read the ticks); it scales speed and odometry. |
| `pid_period` | `0.05` (s) | Must match `PID_PERIOD_MS` (50) in `firmware/.../src/motors.cpp`. |
| `wheel_radius` | `0.0425` | Metres. The xacro sets 0.045; keep it in sync with `my_controllers_real.yaml`. |
| `wheel_separation` | `0.30` | Metres; read for parity with `diff_cont`. |
| `left_encoder_sign`, `right_encoder_sign` | `1.0` | `-1.0` flips a side's tick direction. |
| `left_command_sign`, `right_command_sign` | `1.0` | `-1.0` flips a side's drive direction. |

Motor polarity, which side is encoded and the left/right mapping are already handled in
the firmware (`firmware/.../include/pinout.h`: `LEFT_MOTOR_INVERT`, `RIGHT_MOTOR_INVERT`,
`SWAP_SIDES`), so the signs above normally stay at `1.0`.

## Firmware constants (not ROS parameters)

PWM limits, PID gains, the open-loop scale for the non-encoded side and the IMU heading
hold live in the firmware and are compiled in at flash time; the ESP32 has no ROS
parameter server.

## Testing on real hardware

```bash
ros2 launch bringup asterix_bringup.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=/asterixbot/cmd_vel
```

Requires the ESP32 on USB with the `/dev/ttyUSB_ESP32` udev rule installed
(`firmware/udev/99-asterixbot-esp32.rules`).
