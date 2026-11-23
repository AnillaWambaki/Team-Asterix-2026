#!/bin/bash
# EKF + AMCL localization test in simulation: drives the mapping route while
# steering on the AMCL pose and logs AMCL / EKF / wheel-odometry error vs
# Gazebo ground truth.
#   bash run_localization_test.sh
TOOLS=$(cd "$(dirname "$0")" && pwd)
# Keep the simulation off the real robot's ROS network (same /asterixbot names, same domain):
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
bash "$TOOLS/sim_cleanup.sh" > /dev/null
ros2 launch bringup launch_sim.launch.py gui:=false localization:=true \
  spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0 > /tmp/loc_sim.log 2>&1 &
# Wait on the launch log, not `ros2 control list_controllers`: that needs the ros2 daemon,
# which hangs under WSL (connect to 127.0.0.1:11511 never completes).
for i in $(seq 1 60); do sleep 2; grep -q "Configured and activated diff_cont" /tmp/loc_sim.log && break; done
sleep 5
echo "amcl: $(ros2 lifecycle get --no-daemon /amcl 2>&1)"
ros2 run ros_gz_bridge parameter_bridge /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V > /tmp/gt_bridge.log 2>&1 &
python3 "$TOOLS/gt_logger.py" /tmp/loc_test.csv > /dev/null 2>&1 &
sleep 3
# mapping_run is reused as a route follower; its map output is discarded
ros2 run navigation mapping_run.py --ros-args -p use_sim_time:=true -p autodrive:=true \
  -p route_file:=$HOME/RDJ-2026/src/navigation/config/mapping_route_sim.yaml \
  -p map_path:=/tmp/loc_test_map 2>&1 | grep -E "Stuck|Stopping"
pkill -f gt_logger.py
python3 "$TOOLS/analyze_log.py" /tmp/loc_test.csv --spawn 0.3 0.3 --map-label AMCL --peaks 0.12 | tail -12
grep -E "range-limited" /tmp/loc_sim.log | tail -3
bash "$TOOLS/sim_cleanup.sh" > /dev/null
