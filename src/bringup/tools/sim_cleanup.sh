#!/bin/bash
# Stops every ROS 2 / Gazebo process from a previous sim run (except the
# ros2 daemon and the calling test scripts). Leftover robot_state_publishers
# etc. publish conflicting TF and silently ruin the next run.
for pid in $(pgrep -f '/opt/ros/jazzy|gz sim|gz_tools_vendor|ros2 launch|mapping_run|scan_level_filter|gt_logger|nav_goal_test'); do
  [ "$pid" = "$$" ] && continue
  grep -q ros2cli.daemon /proc/$pid/cmdline 2>/dev/null && continue
  grep -qE "sim_cleanup.sh|run_[a-z_]*test.sh" /proc/$pid/cmdline 2>/dev/null && continue
  kill "$pid" 2>/dev/null
done
sleep 3
for pid in $(pgrep -f '/opt/ros/jazzy|gz sim|gz_tools_vendor'); do
  grep -q ros2cli.daemon /proc/$pid/cmdline 2>/dev/null || kill -9 "$pid" 2>/dev/null
done
echo "sim processes stopped"
