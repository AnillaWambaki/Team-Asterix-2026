# RDJ-2026 — Asterix

ROS 2 Jazzy (Ubuntu 24.04) software for **Asterix**, our Robotics Dojo 2026 waste-sorting robot: robot model, simulation, SLAM mapping phase, EKF + AMCL localization, Nav2 navigation with dynamic-gate handling, and the serial bridge to the motor/encoder/IMU board.

## Packages (`src/`)

| Package | Contents |
|---|---|
| `description` | URDF/xacro (chassis, 4 skid-steer wheels, RPLidar, MPU6050 IMU, offloader gate), meshes, `ros2_control` (Gazebo + real hardware) |
| `navigation` | slam_toolbox mapping phase (`mapping_run.py`), robot_localization EKF (wheels + gyro), AMCL, Nav2 (RPP controller, gate-aware behavior tree), tilt filter for ramp scans, maps, and the vision-to-Nav2 mission logic (`mission_manager.py`, `config/bins.yaml`) |
| `bringup` | Launch for simulation (`launch_sim`) and the real robot (`launch_robot`, `asterix_bringup`), controller configs, Gazebo dynamic-gate world, RViz configs, simulation test tools (`tools/`) |
| `robot_2_hardware` | `ros2_control` hardware plugin: serial protocol to the ESP32 motor-controller board (`r`/`s`/`m L R`/`b`), plus the hopper servo, ultrasonic and its auto-stop as ROS topics — see its README |
| `mission` | Mission behavior tree (py_trees): classify → loading station → obstacle zone → gate or ramp → colour section, 180° turn, hopper — see [`src/mission/README.md`](src/mission/README.md) |
| `vision` | Camera pipeline: Asterix waste classifier ([`model/asterix/`](src/vision/model/asterix/)) and gate colour mask, published as `/vision/waste_type` and `/vision/gate_status` (`vision_publisher.py`) |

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

## Status and how to test it

| # | Item | Status | How to check it |
|---|---|---|---|
| 1 | Robot `urdf.xacro`, importable into Gazebo | **Done, verified** | `xacro src/description/urdf/asterixbot.urdf.xacro \| check_urdf /dev/stdin`, then `ros2 launch bringup launch_sim.launch.py gui:=false` |
| 2 | LiDAR + slam_toolbox, clean map, 3-minute mapping phase | **Done in simulation** (99.9 % of mapped wall cells within 10 cm, mean 2.7 cm). **Real lidar not yet run** (needs `rplidar_ros` on the Pi) | sim: *Mapping Phase* in [`src/bringup/README.md`](src/bringup/README.md); then `python3 src/bringup/tools/eval_map.py <map> --spawn 0.3 0.3` |
| 3 | robot_localization EKF (wheels + IMU) | **Configured, verified in simulation** (slip test in the bringup README). Real IMU axes/covariances still to check | `ros2 topic hz /asterixbot/odom`; spin left, `ros2 topic echo /asterixbot/imu --field angular_velocity.z` must be positive |
| 4 | AMCL in the static map | **Done in simulation** | `ros2 launch bringup launch_sim.launch.py localization:=true map:=<map.yaml>`; check `map -> odom` in RViz |
| 5 | Nav2 costmaps tuned, behavior tree | **Tuned and tested in simulation** (gate open / closed / closing). Known issue below. Not yet tried on the robot | `bash src/bringup/tools/run_gate_test.sh open\|closed\|dynamic` |
| 6 | Nav2 connected to the ESP32 through the Pi | **Partly**: serial protocol, plugin and firmware match and link up (`p`/`b` replies). Nav2 on the real robot not yet tested | `python3 -m serial.tools.miniterm <port> 115200`, type `p` then `b`; see [`firmware/Robotics_Dojo_Rover_2026/README.md`](firmware/Robotics_Dojo_Rover_2026/README.md) |
| 7 | teleop_twist_keyboard spins the real motors | **Spins the motors**; left/right turn direction, wheel-speed balance and start-up speed are being re-tested after a firmware fix | teleop command in *Quick start*, wheels off the ground |
| 8 | ESP32 ticks update the odom frame in RViz | **Not confirmed on the robot.** Right ticks are *estimated* (right wheels have no encoders) | `ros2 topic echo /asterixbot/wheel_odom --once`; push the robot and watch it move in RViz |
| 9 | Subscribes to `/vision/waste_type` and `/vision/gate_status` | **Done**: `vision_publisher.py` publishes both (plus `/vision/detections`, JSON boxes); `mission_manager.py` subscribes. Waste type comes from the **Robotics Dojo YOLO26n detector on the AI HAT+** (`backend: auto`, `src/vision/hailo/`), falling back to the TFLite classifier when no `.hef` is present. Gate colour range is **uncalibrated** | `ros2 launch vision vision.launch.py`; camera preview: `./start_picam_classifier.sh`; without a camera: `ros2 topic pub -r 2 /vision/waste_type std_msgs/msg/String "{data: metal}"` |
| 10 | Logic that picks the Nav2 goal from the bin data | **Done and tested end to end in simulation** (labels -> Nav2 goal -> "Reached the goal"). **Bin coordinates in `config/bins.yaml` are placeholders**; the node will not move the robot until `bins_calibrated: true` | `python3 -m pytest src/navigation/test src/vision/test`; `ros2 launch navigation mission.launch.py` |

### Vision to Nav2

```
camera -> vision_publisher.py -> /vision/waste_type  (plastic | metal | organic | none | uncertain)
                              -> /vision/detections (JSON boxes, AI HAT backend)
                              -> /vision/gate_status (open | closed)
/vision/waste_type -> mission_manager.py -> Nav2 navigate_to_pose -> bin goal (config/bins.yaml, map frame)
                                         -> /mission/state
```
A label has to make up 4 of the last 5 messages before the robot moves, and the same label is ignored for `rearm_s` after a trip. Measure each bin in RViz (Publish Point on the saved map), put the poses in `src/navigation/config/bins.yaml` and set `bins_calibrated: true`. In simulation, `ros2 launch navigation mission.launch.py allow_uncalibrated:=true use_sim_time:=true` drives to whatever is in the file.

## Known issues

* **Gate closes while the robot is in the corridor -> goal aborts** (re-measured 2026-10-23, `run_gate_test.sh dynamic`: ABORTED after 58 s; `closed` from the start still SUCCEEDS via Path 1 in 75 s). The BT detects the block and runs BackUp and the gate wait, but each replan is judged blocked again (the planner routes back through the closed gate), the recoveries cycle (Spin, ShortWait, ClearNearby) and a later BackUp fails with `Collision Ahead`. Suspect: the `ClearNearby` recovery clears the costmap within 1.0 m of the robot (`behavior_trees/navigate_to_pose_gate_aware.xml`), and the robot is only ~0.7 m from the gate, so it erases the closed gate before the replan. Not yet fixed. Ideas: shrink or drop that clear, keep the gate as a persistent obstacle, or use `/vision/gate_status` to force the Path 1 route.
* Real-robot parameters still to calibrate on the field: encoder ticks/rev, wheel/encoder signs, `wheel_separation_multiplier`, IMU mounting.
* **Mission poses are placeholders** (`src/mission/config/mission.yaml`) - measure them on the real map.
* **Ultrasonic gives no echo** (checked 2026-10-26: the echo pin never goes high), so the ESP32 auto-stop is untested on hardware - check the HC-SR04's 5 V supply and wiring.
* **AI HAT sometimes not detected:** on one boot (2026-10-25) the Hailo-8L didn't show up in `lspci`; after a power cycle it did, with no config change. If `hailortcli scan` finds nothing, reseat the HAT's PCIe ribbon cable and power-cycle. Without the HAT, vision falls back to the CPU TFLite model.
