# mission — Asterix mission behavior tree (py_trees)

Runs one waste run from start to finish. It decides **where to go next**; Nav2 (with its own gate-aware tree, `navigation/behavior_trees/navigate_to_pose_gate_aware.xml`) does each individual drive.

Built with [`py_trees_ros`](https://py-trees-ros.readthedocs.io) (`sudo apt install ros-jazzy-py-trees-ros`).

## The run

| Step | What the robot does | Uses |
|---|---|---|
| i. Classify | Waits until `/vision/waste_type` reports the same type (`plastic` / `metal` / `organic`) 3 times in a row | camera, `vision_publisher.py` |
| ii. To loading station | Drives to the loading station for that waste type | Nav2 `navigate_to_pose` |
| iii. Collect | Turns the ESP32 auto-stop **off**, drives 0.25 m in under the station, waits 5 s to be loaded, backs out, auto-stop back **on** | Nav2 `drive_on_heading`, `backup` |
| iv. Obstacle zone | Drives to the zone exit. Nav2 avoids what the lidar sees; if the ultrasonic sees something closer than 0.15 m the drive is cancelled, the robot waits 2 s and tries again (up to 5 times) | Nav2, `/asterixbot/ultrasonic` |
| v. Closed gate | Drives to just before the gate and waits up to 3.5 s for it to open (lidar: nothing within 0.8 m straight ahead). Open → through the gate. Still closed → back and over the ramp waypoints | `/asterixbot/scan` (or `/vision/gate_status`) |
| vi. Offload | Drives to the colour section for the waste, **checks its colour with the camera** (`/vision/bin_colour` must match; not confirmed in 3 s → warns and trusts the pose, or with `colour_check_required` doesn't drop), **turns 180°**, opens the hopper (162° → 90°, clockwise), waits 2 s, closes it (→ 162°) | Nav2 `spin`, camera, `/asterixbot/hopper_angle` |
| vii. Finish | Drives to the **finish zone** (`finish`), then a **controlled stop**: zero velocity until odometry shows the robot still for 1 s | Nav2, `/asterixbot/cmd_vel`, `/asterixbot/odom` |

Colour sections (Robotics Dojo 2026 evaluation guide): **BLUE = plastic, GREEN = organic, RED = metal**. The guide scores colour detection (5), bin selection (5), placement (3), navigating to the finish (2) and a controlled stop in the finish zone (2).

Print the tree (no ROS needed):

```bash
ros2 run mission mission_tree.py --render
```

## Run it

```bash
# 1. robot base + lidar + EKF
ros2 launch bringup asterix_bringup.launch.py
# 2. localization + Nav2
ros2 launch navigation nav2_bringup.launch.py map:=$HOME/RDJ-2026/src/navigation/maps/gamefield.yaml
# 3. camera
ros2 launch vision vision.launch.py
# 4. the mission
ros2 launch mission mission.launch.py
```

The mission node exits when the run is done and prints the final tree with each step's result. To use edited parameters without rebuilding:

```bash
ros2 launch mission mission.launch.py params:=$HOME/RDJ-2026/src/mission/config/mission.yaml
```

## Everything at once, and at boot

`launch/robot.launch.py` starts the whole robot: `asterix_bringup` (base, lidar, EKF), Nav2 after 5 s, vision, and the mission tree after 15 s. The tree then **holds the robot still until it is started**:

```bash
ros2 launch mission robot.launch.py                       # map:=..., use_vision:=false
ros2 topic pub --once /mission/start std_msgs/msg/Empty   # go
```

When a run ends (or fails) the mission node restarts after 2 s and waits for the next start. With `wait_for_start:=false` the run starts by itself once Nav2 is up, and runs once.

### Quick test on the live map (no saved map) - one command

```bash
~/RDJ-2026/src/mission/test/run_live_test.sh           # starts driving by itself (~25 s)
~/RDJ-2026/src/mission/test/run_live_test.sh --wait    # holds still until /mission/start
```

It stops anything left from earlier runs (`bringup/tools/start_robot.sh --stop`), then runs `robot.launch.py slam:=true` with `config/mission_test.yaml`: slam_toolbox maps while Nav2 drives on that live map, with the tilt scan filter started by Nav2's launch (`scan_filter:=true` - without it the collision monitor blocks every command) and **Nav2's standard replanning tree** (the gate-aware tree treats every small costmap shift in a room as a blocked path and never drives). Ctrl+C stops everything; output also in `~/mission_run.log`.

`mission_test.yaml`'s poses are in the live map's frame - measured from where the robot stands when the run starts. To set up a test area:

1. Pick an **open area**: every point, the start, and the routes between them **at least ~0.5 m from walls**. The robot is 0.26 x 0.30 m and Nav2 keeps a margin; at ~0.2 m (tried 2026-10-26) the controller reports "collision ahead" everywhere and only spins/backs up.
2. Run the test once with `--wait` (nothing moves), drive a little with the arrow teleop so the map covers the points, and click them in RViz with **Publish Point** while recording: `ros2 topic echo /clicked_point --csv | tee ~/checkpoints.csv`.
3. Put them in `mission_test.yaml` (P1 classify + loading, P2 obstacles / gate check, P3 drop-off), Ctrl+C, put the robot back on the start spot, run again.

### Boot service (`systemd/asterix-robot.service`)

Runs `robot.launch.py` at boot as user `asterix` on **ROS domain 0** (same as `~/.bashrc`). Nothing moves until the start message.

```bash
~/RDJ-2026/src/mission/systemd/install.sh            # install + enable (from next boot)
~/RDJ-2026/src/mission/systemd/install.sh --now      # ...and start it now
~/RDJ-2026/src/mission/systemd/install.sh --remove   # stop, disable, remove
journalctl -u asterix-robot -f                       # logs
```

**While the service runs it owns the ESP32 and the lidar.** Stop it before any manual session (mapping, teleop, firmware flashing), start it again afterwards:

```bash
sudo systemctl stop asterix-robot
sudo systemctl start asterix-robot
```

Install it only once `src/navigation/maps/gamefield.pgm` is a real map (a few KB or more, not a 57-byte header) — without one, `map_server` fails and Nav2 never activates.

Domain 0 is shared with anything else on the network: a laptop running the simulation on domain 0 mixes its `/asterixbot/...` topics with the real robot's. Keep the sim on another domain (`export ROS_DOMAIN_ID=1`) while the real robot runs.

## Configuration — `config/mission.yaml`

**All poses ship as `[0.0, 0.0, 0.0]` placeholders.** Measure each one on the real map before running: RViz with Fixed Frame `map`, then **2D Goal Pose** (gives x, y and heading) or **Publish Point**. Poses are `[x, y, yaw]` in metres and radians. Write every number as a float (`0.0`, not `0`) — ROS rejects lists that mix ints and floats.

| Parameter | Default | Meaning |
|---|---|---|
| `wait_for_start` | false | Hold still until `/mission/start` (robot.launch.py sets it) |
| `classify_pose` | `[0.0]` (off) | `[x, y, yaw]` to drive to before classifying; off = classify where it stands |
| `loading.plastic` / `.metal` / `.organic` | placeholder | The loading station's zone for each waste type: in front of the zone, facing in |
| `dock_distance`, `dock_speed` | 0.25 m, 0.06 m/s | Straight drive in under the station (and back out); 0 = no drive-in, just wait |
| `load_wait` | 5.0 s | Time parked under the station |
| `undock` | true | Back out the way it came in |
| `obstacle_zone_exit` | placeholder | Far side of the dynamic obstacle zone |
| `esp32_stop_cm` | 15.0 | ESP32 auto-stop distance (off while docking) |
| `ultrasonic_stop_distance` | 0.15 m | Tree cancels the drive and pauses inside this |
| `obstacle_retries`, `obstacle_pause` | 5, 2.0 s | Retries through the obstacle zone, wait between |
| `gate_approach` | placeholder | ~0.4 m before the gate, facing it |
| `gate_through` | placeholder | Just past the gate |
| `gate_wait` | 3.5 s | Rule: the gate opens within 3 s |
| `gate_source` | `lidar` | `lidar`, `vision` (stop-sign colour, calibrate first) or `either` |
| `gate_open_range` | 0.8 m | Clear distance straight ahead that counts as open |
| `ramp_route` | placeholder | Ramp waypoints, flat list `[x1, y1, yaw1, x2, y2, yaw2, ...]` |
| `offload.plastic` / `.organic` / `.metal` | placeholder | BLUE / GREEN / RED section: in front of it, facing it |
| `bin_colour.plastic` / `.organic` / `.metal` | blue / green / red | Colour the camera must see there |
| `colour_check_timeout`, `colour_check_stable` | 3.0 s, 2 | How long to look; matching readings in a row |
| `colour_check_required` | false | true: wrong or unseen colour → no drop, run fails. false: warn, trust the pose |
| `offload_turn` | 3.14159 rad | 180° turn in the section before dropping |
| `hopper_closed_angle` | 162.0° | Door closed (also the ESP32's power-up position) |
| `hopper_open_angle` | 90.0° | Door open — reached by turning clockwise from 162° |
| `hopper_open_time` | 2.0 s | Door open time |
| `finish` | `[0.0]` (off) / placeholder | Finish zone `[x, y, yaw]`; off = just stop where it dropped |
| `stop_hold` | 1.0 s | Time still before the controlled stop counts |
| `runs`, `home` | 1, placeholder | More than one run: return to `home` between runs |
| `classify_stable_count`, `classify_timeout` | 3, 0.0 s | Matching labels needed; 0 = wait forever |

## Topics used

| Topic | Type | Direction |
|---|---|---|
| `/vision/waste_type` | `std_msgs/String` | in |
| `/vision/gate_status` | `std_msgs/String` | in (`gate_source: vision/either`) |
| `/vision/bin_colour` | `std_msgs/String` (blue / green / red / none) | in (bin colour check) |
| `/asterixbot/odom` | `nav_msgs/Odometry` | in (controlled stop) |
| `/asterixbot/cmd_vel` | `geometry_msgs/TwistStamped` | out (zero velocity, controlled stop) |
| `/asterixbot/scan` | `sensor_msgs/LaserScan` | in (gate check) |
| `/asterixbot/ultrasonic` | `sensor_msgs/Range` | in |
| `/asterixbot/hopper_angle` | `std_msgs/Float32` (deg) | out |
| `/asterixbot/ultrasonic_pan` | `std_msgs/Float32` (deg, 90 = ahead) | out |
| `/asterixbot/ultrasonic_stop_cm` | `std_msgs/Float32` (cm, 0 = off) | out |
| `navigate_to_pose`, `spin`, `drive_on_heading`, `backup` | Nav2 actions | client |

The hopper/ultrasonic topics are served by the `robot_2_hardware` plugin, which passes them to the ESP32 over serial (see its README).

## Test without the robot

`test/fake_robot.py` stands in for Nav2, the camera, the lidar and the ESP32 (every Nav2 action succeeds after 0.3 s). `test/run_fake_mission.sh` runs three scenarios on ROS domain 77, so it never talks to a running robot:

```bash
src/mission/test/run_fake_mission.sh
```

| Scenario | Expected |
|---|---|
| A: metal, ultrasonic blocks 1 s, gate opens after 1 s | pauses and retries the obstacle zone, then via the gate, offloads at the metal (RED) pose, red confirmed, controlled stop |
| B: plastic, gate never opens | waits 3.5 s at the gate, then the two ramp waypoints, offloads at plastic (BLUE) |
| C: organic, gate already open | straight through, offloads at organic (GREEN) |
| E: plastic, camera sees red at the bin | warns "Bin colour not confirmed", still drops (pose trusted) |
| F: organic, camera sees blue, `colour_check_required:=true` | "Bin colour check FAILED - not dropping", run ends FAILURE, no hopper open |

Each prints the goals, hopper commands and `Mission finished: SUCCESS`.

## Known gaps

* **Poses are placeholders** — nothing drives anywhere useful until `mission.yaml` is filled in.
* **Docking under the station** uses Nav2's `drive_on_heading`, which checks the local costmap for collisions and may refuse if it sees the station as an obstacle. Test on the real station.
* **Ultrasonic**: on 2026-10-26 the sensor returned no echo at all (the ESP32 saw no edges on the echo pin), so the ultrasonic guard and ESP32 auto-stop are untested on hardware. Check the 5 V supply, Trig GPIO11 / Echo GPIO12, and the echo voltage divider.
