#!/bin/bash
# Nav2 dynamic-gate test in simulation.
#   bash run_gate_test.sh open     # gate open   -> expect PATH 2, no backup
#   bash run_gate_test.sh closed   # gate closed from the start -> seen from the junction, PATH 1
#   bash run_gate_test.sh dynamic  # gate open at the start, closes once the robot is in the
#                                  # corridor -> blocked, BackUp, wait, reroute to PATH 1
#   bash run_gate_test.sh reopen   # as dynamic, but the gate reopens 3 s later (during the
#                                  # wait) -> BackUp, wait, continue on PATH 2
# Robot starts in the open band above the left corridor, facing south; goal is below
# the gate. Path 2 (straight down, through the gate, 2.25 m) is ~1 m shorter than
# Path 1 (middle ramp), so Nav2 tries it first whenever it doesn't know the
# gate is closed.
GATE=${1:-closed}
SPAWN_X=${SPAWN_X:--1.15}; SPAWN_Y=${SPAWN_Y:-0.25}; SPAWN_YAW=${SPAWN_YAW:--1.5708}
GOAL_X=${GOAL_X:--1.15}; GOAL_Y=${GOAL_Y:--2.0}
TOOLS=$(cd "$(dirname "$0")" && pwd)

# Keep the simulation off the real robot's ROS network (same /asterixbot names, same domain):
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
bash "$TOOLS/sim_cleanup.sh" > /dev/null
ros2 launch bringup launch_sim.launch.py gui:=false localization:=true \
  spawn_x:=$SPAWN_X spawn_y:=$SPAWN_Y spawn_yaw:=$SPAWN_YAW > /tmp/gate_sim.log 2>&1 &
# Wait on the launch log, not `ros2 control list_controllers`: that needs the ros2 daemon,
# which hangs under WSL (connect to 127.0.0.1:11511 never completes).
for i in $(seq 1 60); do sleep 2; grep -q "Configured and activated diff_cont" /tmp/gate_sim.log && break; done
python3 "$TOOLS/gate.py" "$([ "$GATE" = closed ] && echo close || echo open)"
ros2 run ros_gz_bridge parameter_bridge /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V > /tmp/gt_bridge.log 2>&1 &
ros2 launch navigation nav2_bringup.launch.py use_sim_time:=true localization:=false > /tmp/gate_nav2.log 2>&1 &
for i in $(seq 1 60); do sleep 2; grep -q "lifecycle_manager_navigation.*Managed nodes are active" /tmp/gate_nav2.log && break; done
echo "nav2: $(grep -o "lifecycle_manager_navigation.*Managed nodes are active" /tmp/gate_nav2.log | tail -1 | sed "s/\x1b\[[0-9;]*m//g")"
sleep 3
EXTRA=""
[ "$GATE" = dynamic ] && EXTRA="--close-gate-at-y ${CLOSE_AT_Y:--0.4}"
[ "$GATE" = reopen ] && EXTRA="--close-gate-at-y ${CLOSE_AT_Y:--0.4} --reopen-after ${REOPEN_AFTER:-3}"
python3 "$TOOLS/nav_goal_test.py" --goal-world $GOAL_X $GOAL_Y --spawn 0.3 0.3 $EXTRA
echo "--- nav2 warnings/errors:"
grep -E "ERROR|WARN" /tmp/gate_nav2.log | grep -vE "TF_OLD|Possible reasons" | cut -c1-200 | sort | uniq -c | sort -rn | head -12
bash "$TOOLS/sim_cleanup.sh" > /dev/null
