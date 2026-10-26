#!/usr/bin/env bash
# Runs the mission tree against fake_robot.py in a few scenarios and prints
# what each run did. No robot, Nav2 or camera needed; uses its own ROS domain
# so it never talks to a running robot.
#   src/mission/test/run_fake_mission.sh

cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
PARAMS=src/mission/test/test_params.yaml

stop_fake() { pkill -f "lib/mission/fake_robot.py" 2>/dev/null; sleep 1; }

# run <title> <fake_robot args> [start delay s] [extra tree args]
# With a start delay the tree waits for /mission/start, which is sent after
# that many seconds; nothing may move before the "START SENT" line.
run() {
  echo "########## $1"
  stop_fake
  : > /tmp/fake.log
  ros2 run mission fake_robot.py --ros-args $2 >> /tmp/fake.log 2>&1 &
  sleep 2
  local extra=""
  if [[ -n "${3:-}" ]]; then
    extra="-p wait_for_start:=true"
    ( sleep "$3"; echo "START SENT" >> /tmp/fake.log
      ros2 topic pub --once /mission/start std_msgs/msg/Empty > /dev/null ) &
  fi
  timeout 90 ros2 run mission mission_tree.py --ros-args --params-file "$PARAMS" $extra ${4:-} > /tmp/tree.log 2>&1
  echo "tree exit $?"
  stop_fake
  grep -oE "(START SENT|ACTION|CANCELED|HOPPER|US_PAN|US_STOP|STOP .zero).*" /tmp/fake.log
  grep -iE "start signal|Classified|gate|Ultrasonic|Bin colour|Controlled stop|Mission finished|rror|Traceback" /tmp/tree.log \
    | sed "s/^\[[^]]*\] \[[^]]*\] //"
}

run "A: metal, ultrasonic blocks 1 s, gate opens after 1 s" \
    "-p waste:=metal -p gate_opens_after:=1.0 -p ultrasonic_block:=1.0"
run "B: plastic, gate never opens -> ramp" "-p waste:=plastic -p gate_opens_after:=-1.0"
run "C: organic, gate already open" "-p waste:=organic -p gate_opens_after:=0.0"
run "D: waits for the start signal (sent after 4 s)" "-p waste:=metal -p gate_opens_after:=0.0" 4
run "E: plastic, camera sees RED at the bin (wrong) -> warns, still drops" "-p waste:=plastic -p gate_opens_after:=0.0 -p bin_colour:=red"
run "F: organic, wrong bin colour + colour_check_required -> no drop, run fails" "-p waste:=organic -p gate_opens_after:=0.0 -p bin_colour:=blue" "" "-p colour_check_required:=true"
