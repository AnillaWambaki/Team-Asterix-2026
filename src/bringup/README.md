# bringup — Asterix bring-up, simulation and test tools

Part of the Asterix ROS 2 stack: `description` (robot model), `navigation` (SLAM, EKF, AMCL, Nav2, behavior tree), `bringup` (this package: sim + real-robot launch, controllers, worlds, RViz, tools), `robot_2_hardware` (serial bridge to the motor/encoder/IMU board).

This package manages the configuration parameters, network communication interfaces, and unified launch workflows required to initialize and execute the asterixbot system profile.

---

## 🛠️ Execution and Running Instructions

To launch the integrated multi-node simulation graph, execute the master launch file from your workspace root. This single script processes your unified xacro description, fires up the Gazebo simulation environment, handles hardware coordinate entity spawning, and spins up the namespaced parameters link bridge.

```bash
cd ~/RDJ-2026
source install/setup.bash
ros2 launch bringup launch_sim.launch.py
```

The Gazebo window opens by default. On WSL2 without GPU passthrough, add `gui:=false` to run the server only (no window) — Gazebo's software rendering is slow enough to drop sensor data. Use RViz for visualization instead (see below).

### Launch arguments

| Argument | Default | Description |
|---|---|---|
| `use_ros2_control` | `true` | Use the `ros2_control` drive stack. Set `false` to use Gazebo's native `DiffDrive` plugin instead. |
| `gui` | `true` | Open the Gazebo window. `false` = server only (lighter). |
| `slam` | `true` | Run `slam_toolbox` in mapping mode. |
| `localization` | `false` | Localize in a saved map with AMCL instead (slam_toolbox not started). |
| `map` | `navigation/maps/gamefield_sim.yaml` | Map used by `localization:=true`. |
| `world` | `worlds/gamefield_dynamic_gate.world` | Gamefield with the gate as a separate model (`tools/gate.py open\|close`). |
| `spawn_x` / `spawn_y` / `spawn_z` | `-1.18` / `2.44` / `0.05` | Robot's starting position on the gamefield. |
| `spawn_yaw` | `0.0992` | Robot's starting heading (radians). |

Example overriding the spawn point for testing:
```bash
ros2 launch bringup launch_sim.launch.py spawn_x:=0.0 spawn_y:=0.0
```

---

## 🎮 Teleoperation Manual Control

Drive the robot manually around the competition gamefield by opening an independent terminal session, sourcing your workspace, and executing the namespaced keyboard teleoperation package node:

```bash
cd ~/RDJ-2026
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/asterixbot/cmd_vel
```

> **`-p stamped:=true` is required.** On ROS 2 Jazzy, `diff_drive_controller`'s `cmd_vel` input only accepts `geometry_msgs/msg/TwistStamped`; without this flag `teleop_twist_keyboard` publishes plain `Twist` and the robot will not move.

*Ensure your target terminal view retains system pointer focus while executing keystrokes to pass raw linear and angular inputs to the velocity handler.*

Keys: `i` forward, `,` reverse, `j`/`l` turn, `k`/space = stop. The controller has a `cmd_vel_timeout` of 0.5s, so the robot also stops on its own shortly after you stop sending commands.

---

## 🗺️ Mapping Phase (3 minutes)

`navigation/scripts/mapping_run.py` runs the timed mapping phase next to `slam_toolbox`: it waits for SLAM, counts down 180 s, stops the robot 5 s before the deadline and saves

* `navigation/maps/gamefield.pgm` + `.yaml` — occupancy grid for Nav2's `map_server`
* `navigation/maps/gamefield.posegraph` + `.data` — slam_toolbox pose graph (for localization mode)

The map is written from the node's own `/map` subscription, so nothing depends on `map_saver_cli` or slam_toolbox's working directory. Rebuild (`colcon build`) before launching so `nav2_bringup.launch.py` picks the new map up from the install space.

### On the real robot (you drive)

```bash
# terminal 1 (Pi): robot + lidar + slam_toolbox
ros2 launch bringup asterixbot_bringup.launch.py slam:=true
# terminal 2: timer + auto-save (start it on the "go" signal)
ros2 run navigation mapping_run.py
# terminal 3: drive
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/asterixbot/cmd_vel
```

Driving tips for a clean map:

* **Go slow, turn slower.** Skid-steer odometry over-counts turns by ~30%; slow turns give scan matching time to correct it. Controller limits are 0.4 m/s and 2 rad/s, but ~0.2 m/s and gentle arcs map best.
* **Don't accelerate hard.** The 0.11 m wheelbase with a ~0.12 m high centre of mass tips over above ~4.5 m/s²; the controller's acceleration limits (0.6 m/s²) keep teleop safe.
* **Calibrate turning odometry once.** Skid-steer tyres scrub when turning, so odometry over-counts rotation (1.22x in Gazebo). Spin the robot a measured number of turns and set `wheel_separation_multiplier` in `my_controllers_real.yaml` to odom_yaw / true_yaw.
* **Don't rely on loop closure.** It is deliberately limited to ±0.75 m corrections: the long corridors look alike, and an unconstrained closure once teleported the pose 2.3 m. Good driving (above) keeps drift well inside that.
* **Walls only.** The lidar scans at ~0.25 m, so the 3–5 cm ramps are invisible in the map; the 0.48 m walls, station block and circular posts are what gets mapped.

### In simulation (drives itself)

```bash
ros2 launch bringup launch_sim.launch.py gui:=false spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0
ros2 run navigation mapping_run.py --ros-args -p use_sim_time:=true -p autodrive:=true   -p route_file:=$HOME/RDJ-2026/src/navigation/config/mapping_route_sim.yaml   -p map_path:=$HOME/RDJ-2026/src/navigation/maps/gamefield_sim
```

`navigation/config/mapping_route_sim.yaml` is a 21.5 m route (A*-planned on the gamefield mesh, 0.20 m clearance) through every corridor and room, finishing in ~110 s. The follower steers on the SLAM pose, keeps off side walls using the scan, and backs off and retries if it gets wedged. The node saves as soon as the route is done, or at the deadline, whichever comes first.

Checked against the gamefield's true walls: mean wall error 3 cm, 94% of mapped wall cells within 10 cm; SLAM pose stayed within 15 cm of Gazebo ground truth for the whole run.

> **Spawn note:** the default spawn (`-1.18, 2.44`, inherited from robot_2) is inside the top start pen, which the station block closes off (11 cm gaps) — from there the robot can only map the pen. The sim run above spawns in the main maze instead.

### Parameters

| Parameter | Default | |
|---|---|---|
| `duration` | `180.0` | Mapping phase length (s) |
| `save_margin` | `5.0` | Stop + save this many seconds before the end |
| `map_path` | `~/RDJ-2026/src/navigation/maps/gamefield` | Output path, no extension |
| `autodrive` | `false` | Follow `route_file` instead of waiting for teleop |
| `linear_speed` / `max_angular_speed` | `0.2` / `1.2` | Autodrive speeds |

To watch the map build: `rviz2 -d src/bringup/rviz/slam.rviz` (Fixed Frame `map`).

---

## 🧭 Localization (EKF + AMCL)

Two layers, both running in sim and on the robot:

```
 wheel encoders ─┐                                   lidar ─► scan_level_filter ─┐
 (diff_cont)     ├─► EKF (robot_localization) ─► odom → base_footprint           ├─► AMCL ─► map → odom
 MPU6050 gyro  ──┘   /asterixbot/odom              (smooth, drifts slowly)      │   (absolute, vs saved map)
                                                         static map (map_server) ┘
```

| Layer | What it fixes | Config |
|---|---|---|
| **EKF** (`ekf_node`) | Skid-steer/sand slip in **rotation**: yaw rate comes from the gyro, which measures the chassis' real turn no matter what the wheels do. Forward speed comes from the wheels. | `navigation/config/ekf.yaml`, wheel covariances in `my_controllers*.yaml` |
| **scan_level_filter** | On the 7° ramps the tilted scan plane hits the floor ~2 m out; while tilted (IMU roll/pitch > 1°) beams beyond 80 % of that distance are blanked. | `navigation/scripts/scan_level_filter.py` |
| **AMCL** | Everything odometry can't see — including **forward** slip (wheels spinning in sand while the robot stands still), which no gyro detects. Matches the lidar against the saved map. | `amcl:` section of `navigation/config/nav2_params.yaml` |

Topics: `diff_cont` → `/asterixbot/wheel_odom` (no TF), IMU → `/asterixbot/imu`, EKF → `/asterixbot/odom` + `odom→base_footprint`, AMCL → `map→odom`.

### Run it

```bash
# sim: localize in the map from the mapping phase (slam_toolbox is not started)
ros2 launch bringup launch_sim.launch.py gui:=false localization:=true     spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0 map:=<path>/gamefield_sim.yaml

# real robot: robot + lidar + EKF, then map_server + AMCL (+ filter)
ros2 launch bringup asterixbot_bringup.launch.py
ros2 launch navigation amcl.launch.py map:=$HOME/RDJ-2026/src/navigation/maps/gamefield.yaml
# (or nav2_bringup.launch.py, which runs the same localization plus Nav2)
```

The map frame is wherever the robot **started the mapping phase**, so start from the same spot (initial pose `0,0,0`) or pass `x:= y:= yaw:=` to `amcl.launch.py` / use RViz **2D Pose Estimate**. Don't run AMCL and slam_toolbox together — both publish `map→odom`.

### Results in simulation (vs Gazebo ground truth)

Full 21.5 m route over both ramps, robot steering on the AMCL pose:

| | position error mean / 95 % / max | heading error mean / max |
|---|---|---|
| wheel odometry only | 0.19–0.32 / 0.33–0.67 / 0.34–0.75 m | 3.3–9.5° / 7.5–18.7° |
| **EKF** (wheels + gyro) | 0.14–0.20 / 0.20–0.31 / 0.23–0.31 m | 1.6–1.9° / 5.2–6.0° |
| **AMCL** | **0.04 / 0.12 / 0.18 m** | **1.5° / 5.6°** |

Slip test (driven into a wall, wheels spinning ~4 s = 1.1–1.4 m of travel that never happened): wheel odometry and the EKF both report it all; AMCL is pulled up to ~0.5–0.7 m while stuck and snaps back to **6 cm** as soon as the robot moves on. That wall-push is a worst case — the wall being pushed is closer than the lidar's 0.12 m minimum range, so AMCL can't see it; on a ramp the corridor walls stay in view.

### On the real robot — check before trusting it

* **IMU wiring/orientation.** `imu_link` assumes the MPU6050's axes match the robot's (x forward, z up) at the chassis centre (`description/urdf/imu.xacro`). Spin the robot left: `ros2 topic echo /asterixbot/imu --field angular_velocity.z` must be **positive**. If not, fix the joint's `rpy`.
* **Gyro bias.** The firmware calibrates offsets at power-up (`calcOffsets()`, ~2 s) — keep the robot still then.
* **Covariances** (`imu_broad` in `my_controllers_real.yaml`, wheel twist in the same file) are estimates; if `/asterixbot/odom` lags real turns, lower the wheel vyaw trust further.

---

## 🚦 Navigation & the dynamic gate (Nav2)

### The two paths

The gamefield's **dynamic gate** (barrier arm + stop sign) sits across the long left corridor at world y ≈ −1.55. From the open band in the middle of the field there are two ways to the bottom-left area:

* **Path 2** — straight down the left corridor, through the gate (shorter).
* **Path 1** — the middle 7° sand ramp (longer).

The gate is **not in the static map** (`tools/erase_gate_from_map.py`). The costmaps learn its state live from the lidar: a closed gate is marked as an obstacle and kept until the lidar sees through it again.

### Behaviour

| Situation | What the robot does |
|---|---|
| Gate open | Path 2 |
| Gate closed, visible from the junction | Plans Path 1 straight away |
| Gate closes while the robot is in Path 2 | Replanner switches to Path 1 within ~1 s; the robot **reverses back up the corridor** along the new path to open space, turns there and takes Path 1 |

### Configuration

* **Costmaps** (`navigation/config/nav2_params.yaml`): real rectangular footprint (0.255 × 0.30 m, +1 cm padding) instead of a circle; inflation radius **0.55 m** with scaling 5.0, so paths run down corridor centres and keep ~0.4–0.5 m off walls where there is room while the 0.57–0.63 m corridors stay passable. Both costmaps use the tilt-filtered `/asterixbot/scan_level`; the local costmap also includes the static map.
* **Controller**: Regulated Pure Pursuit wrapped in the Rotation Shim. RPP **reverses along a path that lies behind the robot** (`allow_reversing`) — that's the back-out from the closed gate; a 180° turn on the spot in a 0.6 m corridor collides. The shim only turns the robot to the **goal heading** on arrival. Speeds/accelerations match `diff_cont` (0.25 m/s cruise, ≤ 0.6 m/s², well under the ~4.5 m/s² tipping point). MPPI was tried first and dropped: it saturated the CPU (sim at 0.35× real time) and barely moved.
* **Behavior tree** (`navigation/behavior_trees/navigate_to_pose_gate_aware.xml`, loaded by `nav2_bringup.launch.py`): replans at 1 Hz, stops following as soon as the current path is blocked (`IsPathValid`), and on failure runs **BackUp → Wait → Spin → clear-around-robot**. Unlike Nav2's default tree it **never clears the whole global costmap** — that would erase the gate the robot just saw and send it straight back. The BackUp recovery is the fallback if the controller gets stuck; in the tests the controller's own reversing handled the gate.
* `bt_navigator.default_server_timeout` raised to 200 ms — at Nav2's 20 ms default the planner didn't answer in time on a loaded CPU.

### Run it

```bash
# simulation: sim + AMCL, then Nav2 (use RViz "Nav2 Goal" or tools/nav_goal_test.py)
ros2 launch bringup launch_sim.launch.py gui:=false localization:=true spawn_x:=-1.15 spawn_y:=0.25 spawn_yaw:=-1.5708
ros2 launch navigation nav2_bringup.launch.py use_sim_time:=true localization:=false
python3 src/bringup/tools/gate.py close      # or open, while it runs

# real robot
ros2 launch bringup asterixbot_bringup.launch.py
ros2 launch navigation nav2_bringup.launch.py map:=<path>/gamefield.yaml
```

**Before using a real map:** erase the gate from it once — find the gate's corners in RViz (Publish Point) and run
`python3 tools/erase_gate_from_map.py <map> --box XMIN XMAX YMIN YMAX` (map frame).

### Tested in simulation (`tools/run_gate_test.sh open|closed|dynamic`)

| Scenario | Route | Result |
|---|---|---|
| gate open | Path 2 | succeeded, 17.5 s |
| gate closed from the start | Path 1 | succeeded, 69 s |
| gate closes with the robot in Path 2 | reversed out → Path 1 | succeeded, 92 s |

### Ordered checkpoint inspection mission

`navigation/config/checkpoints.yaml` contains the nine map-frame points collected
with RViz Publish Point, in the order they were provided. The checkpoint mission
reads the active `/map` geometry and faces each goal toward the map-grid center.
At each successfully reached point it listens for up to 8 seconds for a stable
waste label (4 of 5 vision messages), logs that label or
`no_stable_detection`, then moves to the next point. The camera/vision node stays
running throughout; it is only the mission's label collection that is limited
to each stop.

On the real robot, first save a complete map and verify localization/scan
alignment. Start the robot bringup without SLAM, then Nav2 with the saved map.
Set the ROS/DDS environment consistently in each terminal, including the
current network interface address on both machines. Use the actual path to the
saved map YAML when starting Nav2:

```bash
# Terminal 1: robot bringup, with SLAM disabled
ros2 launch bringup asterixbot_bringup.launch.py
# Terminal 2: Nav2 with the saved map (replace with your map's .yaml path)
ros2 launch navigation nav2_bringup.launch.py map:=/path/to/field_test.yaml
# Terminal 3: start the camera/vision classifier
ros2 launch vision vision.launch.py
# Terminal 4: start the ordered checkpoint mission
ros2 launch navigation checkpoint_mission.launch.py
```

Monitor the progress/results with:

```bash
ros2 topic echo /mission/checkpoint_state
```

The mission stops on a rejected or failed navigation goal rather than silently
skipping a checkpoint. Review every point on the saved map before enabling
autonomous driving: goals must be on traversable floor with clearance for the
robot footprint. Adjust the coordinates in `navigation/config/checkpoints.yaml`
if a clicked point lies on a wall or obstacle. Do not run the bin-directed
`mission.launch.py` at the same time.

Wall-clock times at ~0.35× real time. The robot's centre stayed ≥ 0.25 m from every wall (half-width 0.15 m). The simulation's default world is now `worlds/gamefield_dynamic_gate.world` (the same field with the gate as a separate model, closed at start).

---

## 📡 Isolated Architecture Verification

In strict alignment with lab safety rules, all **topics** operate inside the `/asterixbot` namespace to avoid real-world radio and network node collisions during testing.

> **Note:** `tf` and `tf_static` are the exception — `tf2` broadcasters always publish to the **global** `/tf`/`/tf_static` topics regardless of node namespace, by ROS 2 design (the same is true of `/clock`). Frame *names* within the tf tree (`base_link`, `chassis`, `laser_frame`, etc.) are also unprefixed/global, not `/asterixbot/...`-namespaced, so they resolve consistently for RViz, `slam_toolbox`, and any other tooling that expects the standard frame names.

### Active unique topics
Below is the running status capture showing the isolated topics:

![alt text](slam_topic_list.png)

* **Velocity Controller Interface:** `/asterixbot/cmd_vel` (`geometry_msgs/msg/TwistStamped`)
* **LiDAR Sensor Array Feed:** `/asterixbot/scan`
* **Odometry Tracking feed:** `/asterixbot/odom`
* **Robot Description:** `/asterixbot/robot_description`
* **Occupancy Map:** `/map` (unnamespaced — published by `slam_toolbox`)
* **Transform Tree Data:** `/tf`, `/tf_static` (global, not namespaced — see note above)