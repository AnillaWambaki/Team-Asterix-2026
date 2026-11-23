#!/bin/bash
# Wheel-slip test: pushes the robot into a wall so its wheels spin, and shows
# how far wheel odometry / the EKF / AMCL are dragged off (vs ground truth).
#   bash run_slip_test.sh
TOOLS=$(cd "$(dirname "$0")" && pwd)
# Keep the simulation off the real robot's ROS network (same /asterixbot names, same domain):
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
bash "$TOOLS/sim_cleanup.sh" > /dev/null
ros2 launch bringup launch_sim.launch.py gui:=false localization:=true \
  spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0 > /tmp/slip_sim.log 2>&1 &
# Wait on the launch log, not `ros2 control list_controllers`: that needs the ros2 daemon,
# which hangs under WSL (connect to 127.0.0.1:11511 never completes).
for i in $(seq 1 60); do sleep 2; grep -q "Configured and activated diff_cont" /tmp/slip_sim.log && break; done
sleep 5
ros2 run ros_gz_bridge parameter_bridge /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V > /tmp/gt_bridge.log 2>&1 &
python3 "$TOOLS/gt_logger.py" /tmp/slip_test.csv > /dev/null 2>&1 &
sleep 3
python3 "$TOOLS/slip_drive.py"
sleep 2; pkill -f gt_logger.py
python3 "$TOOLS/analyze_log.py" /tmp/slip_test.csv --spawn 0.3 0.3 --map-label AMCL
bash "$TOOLS/sim_cleanup.sh" > /dev/null
