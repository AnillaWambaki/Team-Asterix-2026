# RDJ-2026 — Asterix

ROS 2 Jazzy (Ubuntu 24.04) software for **Asterix**, our Robotics Dojo 2026 waste-sorting robot: robot model, simulation, SLAM mapping phase, EKF + AMCL localization, Nav2 navigation with dynamic-gate handling, and the serial bridge to the motor/encoder/IMU board.

## Packages (`src/`)

| Package | Contents |
|---|---|
| `description` | URDF/xacro (chassis, 4 skid-steer wheels, RPLidar, MPU6050 IMU, offloader gate), meshes, `ros2_control` (Gazebo + real hardware) |
| `navigation` | slam_toolbox mapping phase (`mapping_run.py`), robot_localization EKF (wheels + gyro), AMCL, Nav2 (RPP controller, gate-aware behavior tree), tilt filter for ramp scans, maps |
| `bringup` | Launch for simulation (`launch_sim`) and the real robot (`launch_robot`, `asterix_bringup`), controller configs, Gazebo dynamic-gate world, RViz configs, simulation test tools (`tools/`) |
| `robot_2_hardware` | `ros2_control` hardware plugin: serial protocol to the ESP32 motor-controller board (`r`/`s`/`m L R`/`b`), plus the hopper servo, ultrasonic and its auto-stop as ROS topics — see its README |
| `mission` | Mission behavior tree (py_trees): classify → loading station → obstacle zone → gate or ramp → colour section, 180° turn, hopper — see [`src/mission/README.md`](src/mission/README.md) |
| `vision` | Vision package, including the Asterix waste classifier in [`src/vision/model/asterix/`](src/vision/model/asterix/) |

## Build

```bash
cd ~/RDJ-2026
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Simulation also needs: `ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-robot-localization ros-jazzy-twist-mux ros-jazzy-twist-stamper ros-jazzy-teleop-twist-keyboard`. On the robot also `rplidar_ros`.

## Quick start

```bash
# Simulation + 3-minute autonomous mapping phase
ros2 launch bringup launch_sim.launch.py gui:=false spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0
ros2 run navigation mapping_run.py --ros-args -p use_sim_time:=true -p autodrive:=true \
  -p route_file:=$HOME/RDJ-2026/src/navigation/config/mapping_route_sim.yaml

# Drive by hand
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/asterixbot/cmd_vel

# Real robot (Raspberry Pi): base + lidar + EKF (+ slam:=true for the mapping phase).
# start_robot.sh first stops leftovers of earlier launches (duplicate lidar
# drivers / EKFs otherwise ruin the map) - see src/bringup/README.md
bash ~/RDJ-2026/src/bringup/tools/start_robot.sh
ros2 launch navigation nav2_bringup.launch.py map:=<path>/gamefield.yaml

# Full autonomous run: camera, then the mission tree (fill in the poses in
# src/mission/config/mission.yaml first)
ros2 launch vision vision.launch.py
ros2 launch mission mission.launch.py
```

ESP32 firmware (motors, encoders, IMU, servos, ultrasonic auto-stop) is in [`firmware/Robotics_Dojo_Rover_2026/`](firmware/Robotics_Dojo_Rover_2026/README.md), including how to build and flash it from the Pi.

Full documentation — mapping phase, localization, navigation and the dynamic gate, results — is in [`src/bringup/README.md`](src/bringup/README.md); the simulation test harness is described in [`src/bringup/tools/README.md`](src/bringup/tools/README.md).

## Known issues

* **Gate stays closed after the robot backs up:** the behavior tree backs up and waits correctly, and continues on Path 2 when the gate reopens, but if the gate stays closed the replanner currently plans straight back through it and the goal aborts. Under investigation.
* Real-robot parameters still to calibrate on the field: encoder ticks/rev, wheel/encoder signs, `wheel_separation_multiplier`, IMU mounting.
* **Mission poses are placeholders** (`src/mission/config/mission.yaml`) - measure them on the real map.
* **Ultrasonic gives no echo** (checked 2026-10-26: the echo pin never goes high), so the ESP32 auto-stop is untested on hardware - check the HC-SR04's 5 V supply and wiring.
* **AI HAT sometimes not detected:** on one boot (2026-10-25) the Hailo-8L didn't show up in `lspci`; after a power cycle it did, with no config change. If `hailortcli scan` finds nothing, reseat the HAT's PCIe ribbon cable and power-cycle. Without the HAT, vision falls back to the CPU TFLite model.
