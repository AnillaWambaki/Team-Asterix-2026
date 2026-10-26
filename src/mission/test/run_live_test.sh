#!/bin/bash
# One-command test run on the real robot: stops everything left from earlier
# runs, then starts base + lidar, Nav2 (scan filter, room-friendly tree),
# camera and the mission tree.
#
#   src/mission/test/run_live_test.sh                 live SLAM map; run starts by itself (~25 s)
#   src/mission/test/run_live_test.sh --wait          ...hold still until:
#       ros2 topic pub --once -w 1 /mission/start std_msgs/msg/Empty
#   src/mission/test/run_live_test.sh --map cheat_map --wait
#                                                     saved map + AMCL instead of SLAM
#   src/mission/test/run_live_test.sh --map cheat_map --wait --params mission_test_short.yaml
#                                                     2 checkpoints only (classify + offload)
#
# Uses config/mission_test.yaml (test/pick_test_points.py lays the checkpoints out).
#   live SLAM: poses are in the map frame of THIS session (where the robot stood at
#              launch) - re-pick after every restart.
#   --map:     poses stay valid in that saved map's frame. Tell AMCL where the robot
#              is (RViz 2D Pose Estimate) before starting.
# Ctrl+C stops everything; output also in ~/mission_run.log.
WS=${WS:-$HOME/RDJ-2026}
WAIT=false
MAP=""
PARAMS="$WS/src/mission/config/mission_test.yaml"
while [ $# -gt 0 ]; do
  case "$1" in
    --wait) WAIT=true ;;
    --map)  MAP="$2"; shift ;;
    --params) PARAMS="$2"; [ -f "$PARAMS" ] || PARAMS="$WS/src/mission/config/$2"; shift ;;
    *) echo "unknown option: $1"; exit 1 ;;
  esac
  shift
done
if [ -n "$MAP" ]; then
  [ -f "$MAP" ] || MAP="$WS/src/navigation/maps/${MAP%.yaml}.yaml"
  [ -f "$MAP" ] || { echo "no such map: $MAP"; exit 1; }
fi

bash "$WS/src/bringup/tools/start_robot.sh" --stop || exit 1
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
# same DDS as ~/.bashrc (RViz, teleop, ros2 CLI): from tmux/ssh the bashrc is
# not read, the stack falls back to Fast DDS and actions from Cyclone clients hang
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
# ~/.ros/cyclonedds.xml (if present) adds peers outside the Wi-Fi, e.g. a
# laptop over Tailscale; every robot node must use it to be reachable there
[ -f "$HOME/.ros/cyclonedds.xml" ] && export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://$HOME/.ros/cyclonedds.xml}

if [ -n "$MAP" ]; then
  echo "Starting test run on saved map $MAP (AMCL, wait_for_start=$WAIT) - log: ~/mission_run.log"
  ros2 launch mission robot.launch.py slam:=false map:="$MAP" nav_bt:=fast wait_for_start:=$WAIT \
    params:="$PARAMS" 2>&1 | tee ~/mission_run.log
else
  echo "Starting live-map test run (wait_for_start=$WAIT) - log: ~/mission_run.log"
  ros2 launch mission robot.launch.py slam:=true wait_for_start:=$WAIT \
    params:="$PARAMS" 2>&1 | tee ~/mission_run.log
fi
