# RDJ-2026 — Asterix

ROS 2 Jazzy (Ubuntu 24.04) software for **Asterix**, our Robotics Dojo 2026 waste-sorting robot: robot model, simulation, SLAM mapping phase, EKF + AMCL localization, Nav2 navigation with dynamic-gate handling, and the serial bridge to the motor/encoder/IMU board.

## Packages (`src/`)

| Package | Contents |
|---|---|
| `description` | URDF/xacro (chassis, 4 skid-steer wheels, RPLidar, MPU6050 IMU, offloader gate), meshes, `ros2_control` (Gazebo + real hardware) |
| `navigation` | slam_toolbox mapping phase (`mapping_run.py`), robot_localization EKF (wheels + gyro), AMCL, Nav2 (RPP controller, gate-aware behavior tree), tilt filter for ramp scans, maps |
| `bringup` | Launch for simulation (`launch_sim`) and the real robot (`launch_robot`, `zingira_bringup`), controller configs, Gazebo dynamic-gate world, RViz configs, simulation test tools (`tools/`) |
| `robot_2_hardware` | `ros2_control` hardware plugin: serial protocol to the motor-controller board (`r`/`s`/`m L R`/`b`) — see its README |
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

# Real robot (Raspberry Pi): base + lidar + EKF (+ slam:=true for the mapping phase)
ros2 launch bringup zingira_bringup.launch.py
ros2 launch navigation nav2_bringup.launch.py map:=<path>/gamefield.yaml
```

Full documentation — mapping phase, localization, navigation and the dynamic gate, results — is in [`src/bringup/README.md`](src/bringup/README.md); the simulation test harness is described in [`src/bringup/tools/README.md`](src/bringup/tools/README.md).

## Known issues

* **Gate stays closed after the robot backs up:** the behavior tree backs up and waits correctly, and continues on Path 2 when the gate reopens, but if the gate stays closed the replanner currently plans straight back through it and the goal aborts. Under investigation.
* Real-robot parameters still to calibrate on the field: encoder ticks/rev, wheel/encoder signs, `wheel_separation_multiplier`, IMU mounting.
