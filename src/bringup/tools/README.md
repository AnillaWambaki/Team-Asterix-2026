# asterixbot test tools

Simulation test harness for mapping, localization and navigation on the
gamefield. Not installed with the package — run from this folder in WSL, with
the workspace built and sourced. Everything scores against Gazebo ground truth
or the gamefield mesh itself, so results are measured, not eyeballed.

```bash
cd ~/RDJ-2026/src/bringup/tools
source /opt/ros/jazzy/setup.bash && source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
```

## End-to-end tests (each starts and stops its own simulation)

| Script | What it checks | Typical result |
|---|---|---|
| `bash run_mapping_test.sh [map]` | 3-min automated mapping phase: SLAM pose vs ground truth + saved map vs true walls | SLAM ~3 cm mean; map ~99 % of walls within 10 cm |
| `bash run_localization_test.sh` | Full route on EKF + AMCL, both ramps | AMCL ~4 cm mean, ≤0.18 m max |
| `bash run_slip_test.sh` | Wheels spinning against a wall (sand stand-in) | odometry drifts 1+ m, AMCL recovers to <0.1 m |
| `bash run_gate_test.sh open\|closed\|dynamic\|reopen` | Nav2 goal past the dynamic gate | open → Path 2; reopen → BackUp, wait, Path 2; closed → Path 1 |

Run `bash sim_cleanup.sh` if a run was interrupted — leftover
`robot_state_publisher`s publish conflicting TF and ruin the next run.

## Building blocks

| Tool | Purpose |
|---|---|
| `gamefield.py` | Field mesh in world coordinates, rasterizer, gate location (shared module) |
| `plan_route.py` | A* route through the field → `mapping_run.py` route file (`navigation/config/mapping_route_sim.yaml` was made with it) |
| `eval_map.py` | Score a saved map against the real walls |
| `gt_logger.py` + `analyze_log.py` | Log / analyse map-frame, EKF and wheel pose vs ground truth |
| `nav_goal_test.py` | Send a NavigateToPose goal; report path taken, BT recoveries, clearance |
| `slip_drive.py`, `odom_calibration.py` | Slip manoeuvre; skid-steer odometry calibration (→ `wheel_separation_multiplier`) |
| `make_gate_world.py` | Regenerate `worlds/gamefield_dynamic_gate.world` (field + separate gate model) |
| `gate.py open\|close\|status` | Open/close the gate in a running sim |
| `erase_gate_from_map.py` | Remove the gate from a saved map so Nav2 learns its state live |

Ground truth comes from Gazebo's pose topic, bridged by the run scripts:
`ros2 run ros_gz_bridge parameter_bridge /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V`

## Coordinates

Tools take **world** coordinates (Gazebo). The sim maps were built from a
spawn at world (0.3, 0.3), yaw 0, so map frame = world − (0.3, 0.3). The
gate sits across the left corridor at world y ≈ −1.55 (x −1.43…−0.87).
