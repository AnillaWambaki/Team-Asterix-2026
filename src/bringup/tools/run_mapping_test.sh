#!/bin/bash
# Automated 3-minute mapping phase in simulation + accuracy check.
# Drives config/mapping_route_sim.yaml with slam_toolbox, logs SLAM/EKF/wheel
# pose vs Gazebo ground truth and scores the saved map against the real walls.
#   bash run_mapping_test.sh [map_path]      (default /tmp/map_test)
MAP=${1:-/tmp/map_test}
TOOLS=$(cd "$(dirname "$0")" && pwd)
# Keep the simulation off the real robot's ROS network (same /asterixbot names, same domain):
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash; source "${WS:-$HOME/RDJ-2026}/install/setup.bash"
bash "$TOOLS/sim_cleanup.sh" > /dev/null
ros2 launch bringup launch_sim.launch.py gui:=false spawn_x:=0.3 spawn_y:=0.3 spawn_yaw:=0.0 > /tmp/map_sim.log 2>&1 &
# Wait on the launch log, not `ros2 control list_controllers`: that needs the ros2 daemon,
# which hangs under WSL (connect to 127.0.0.1:11511 never completes).
for i in $(seq 1 60); do sleep 2; grep -q "Configured and activated diff_cont" /tmp/map_sim.log && break; done
sleep 5
ros2 run ros_gz_bridge parameter_bridge /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V > /tmp/gt_bridge.log 2>&1 &
python3 "$TOOLS/gt_logger.py" /tmp/map_test.csv > /dev/null 2>&1 &
sleep 3
ros2 run navigation mapping_run.py --ros-args -p use_sim_time:=true -p autodrive:=true \
  -p route_file:=$HOME/RDJ-2026/src/navigation/config/mapping_route_sim.yaml \
  -p map_path:=$MAP 2>&1 | grep -E "Stuck|Stopping|explored"
pkill -f gt_logger.py
python3 "$TOOLS/analyze_log.py" /tmp/map_test.csv --spawn 0.3 0.3 --map-label SLAM
python3 "$TOOLS/eval_map.py" "$MAP" --spawn 0.3 0.3 --png /tmp/map_test_eval.png
bash "$TOOLS/sim_cleanup.sh" > /dev/null
