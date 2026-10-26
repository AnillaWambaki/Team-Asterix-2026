#!/bin/bash
# One-command test run on the real robot, on slam_toolbox's live map (no saved
# map needed): stops everything left from earlier runs, then starts base +
# lidar + SLAM, Nav2 (scan filter, standard tree), camera and the mission tree.
#
#   src/mission/test/run_live_test.sh            run starts by itself (~25 s after launch)
#   src/mission/test/run_live_test.sh --wait     hold still until:
#       ros2 topic pub --once -w 1 /mission/start std_msgs/msg/Empty
#
# Uses config/mission_test.yaml. Its poses are in the live map's frame, i.e.
# measured from where the robot stands when this starts - put it on the same
# start spot each time. Ctrl+C stops everything; output also in ~/mission_run.log.
WS=${WS:-$HOME/RDJ-2026}
WAIT=false
[ "$1" = "--wait" ] && WAIT=true

bash "$WS/src/bringup/tools/start_robot.sh" --stop || exit 1
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

echo "Starting live-map test run (wait_for_start=$WAIT) - log: ~/mission_run.log"
ros2 launch mission robot.launch.py slam:=true wait_for_start:=$WAIT \
  params:="$WS/src/mission/config/mission_test.yaml" 2>&1 | tee ~/mission_run.log
