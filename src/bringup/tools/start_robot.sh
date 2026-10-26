#!/bin/bash
# Starts the real robot's bringup on a clean slate.
#
# A stopped `ros2 launch` often leaves its slow-to-exit children running
# (lidar driver, EKF, robot_state_publisher). The next launch then has two
# lidar drivers fighting over /dev/ttyUSB0 (SL_RESULT_OPERATION_TIMEOUT, scan
# drops to ~0.4 Hz), doubled odometry and conflicting TF - and SLAM smears the
# map. This script stops all of that first, then launches with the output
# also saved to ~/launch.log.
#
#   bash start_robot.sh [launch args]      e.g. bash start_robot.sh slam:=true
#   bash start_robot.sh --stop             only clean up, don't launch
#
# Refuses to run while another bringup launch is still up (stop that one
# with Ctrl+C first), or while the asterix-robot boot service is active.
source /opt/ros/jazzy/setup.bash; source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
# ~/.ros/cyclonedds.xml (if present) adds peers outside the Wi-Fi, e.g. a
# laptop over Tailscale; every robot node must use it to be reachable there
[ -f "$HOME/.ros/cyclonedds.xml" ] && export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://$HOME/.ros/cyclonedds.xml}

if systemctl is-active --quiet asterix-robot 2>/dev/null; then
  echo "The asterix-robot service is running and owns the robot. Stop it first:"
  echo "  sudo systemctl stop asterix-robot"
  exit 1
fi

if [ "$1" != "--stop" ] && pgrep -f 'ros2 launch (bringup|mission)' > /dev/null; then
  echo "A bringup is already running:"
  pgrep -af 'ros2 launch (bringup|mission)' | cut -c1-120
  echo "Stop it (Ctrl+C in its terminal, or: bash $0 --stop), then run this again."
  exit 1
fi

# Robot-side nodes only - teleop, RViz on other machines and the ros2 daemon
# are left alone.
# /usr/local/bin/cam: the vision node's camera capture. If the node dies it
# keeps writing ~1 MB frames to /tmp/asterix-picam-* until the disk is full.
NODES='ros2 launch (bringup|mission|navigation|vision)|lib/rplidar_ros/|lib/controller_manager/|lib/robot_localization/|lib/robot_state_publisher/|lib/slam_toolbox/|lifecycle_starter.py|scan_level_filter.py|lib/nav2_|lib/opennav_|lib/twist_mux/|lib/twist_stamper/|vision_publisher.py|mission_tree.py|/usr/local/bin/cam '

if pgrep -f "$NODES" > /dev/null; then
  echo "Stopping leftover robot processes:"
  pgrep -af "$NODES" | cut -c1-100 | sed 's/^/  /'
  pkill -INT -f "$NODES"
  for i in $(seq 1 10); do pgrep -f "$NODES" > /dev/null || break; sleep 1; done
  pkill -KILL -f "$NODES" 2>/dev/null
  sleep 1
fi

# Frames left by a camera capture that was killed (only dirs no process uses).
for d in /tmp/asterix-picam-*; do
  [ -d "$d" ] && ! fuser -s "$d" 2>/dev/null && rm -rf "$d" && echo "Removed leftover camera frames: $d"
done

free_mb=$(df -m --output=avail / | tail -1)
if [ "$free_mb" -lt 1000 ]; then
  echo "Only ${free_mb} MB free on the SD card - ROS logging and the camera need space. Not launching."
  exit 1
fi

busy=$(fuser /dev/ttyUSB_ESP32 /dev/ttyUSB0 2>/dev/null)
if [ -n "$busy" ]; then
  echo "Serial ports still in use by PID(s):$busy - not launching."
  exit 1
fi
echo "Clean: no robot processes left, ESP32 and lidar ports free."

[ "$1" = "--stop" ] && exit 0

echo "Launching: ros2 launch bringup asterix_bringup.launch.py $*  (log: ~/launch.log)"
ros2 launch bringup asterix_bringup.launch.py "$@" 2>&1 | tee ~/launch.log
