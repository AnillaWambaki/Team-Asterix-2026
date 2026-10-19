#!/usr/bin/env python3
"""Mission manager: turns /vision/waste_type into a Nav2 goal at the matching bin.

  /vision/waste_type  (std_msgs/String)  plastic | metal | organic | uncertain | none
  /vision/gate_status (std_msgs/String)  open | closed | unknown   (reported only:
                      Nav2 already reacts to the gate through the lidar costmaps)
  -> navigate_to_pose (nav2_msgs/NavigateToPose) goal in the `map` frame
  <- /mission/state   (std_msgs/String)  IDLE | NAVIGATING:<label> | SUCCEEDED:<label> | FAILED:<label>

Bin coordinates come from config/bins.yaml (map frame = where the robot started
the mapping phase). The node will not drive anywhere until `bins_calibrated` is
true, or `allow_uncalibrated:=true` is passed for simulation.
"""

import math
import os
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mission_logic import Mission  # noqa: E402

WASTE_TYPES = ('plastic', 'metal', 'organic')


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('bins_calibrated', False)
        self.declare_parameter('allow_uncalibrated', False)
        self.declare_parameter('vote_window', 5)
        self.declare_parameter('votes_needed', 4)
        self.declare_parameter('rearm_s', 10.0)
        self.declare_parameter('action_name', 'navigate_to_pose')
        for w in WASTE_TYPES:
            self.declare_parameter(w, [0.0, 0.0, 0.0])   # x, y, yaw (map frame)

        bins = {w: list(self.get_parameter(w).value) for w in WASTE_TYPES}
        calibrated = self.get_parameter('bins_calibrated').value
        allow = self.get_parameter('allow_uncalibrated').value
        self.mission = Mission(
            bins, calibrated, allow,
            self.get_parameter('vote_window').value,
            self.get_parameter('votes_needed').value,
            self.get_parameter('rearm_s').value)
        if not self.mission.enabled:
            self.get_logger().warn(
                'Bin coordinates are not calibrated (bins_calibrated=false): vision '
                'labels will be ignored and the robot will NOT move. Measure the bins in '
                'the map frame, put them in navigation/config/bins.yaml and set '
                'bins_calibrated: true (or pass allow_uncalibrated:=true in simulation).')

        self.gate_status = 'unknown'
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.create_subscription(String, '/vision/waste_type', self.on_waste, 10)
        self.create_subscription(String, '/vision/gate_status', self.on_gate, 10)
        self.client = ActionClient(self, NavigateToPose, self.get_parameter('action_name').value)
        self.goal_handle = None
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info('mission_manager ready, waiting for /vision/waste_type')

    # -- inputs ---------------------------------------------------------
    def on_gate(self, msg):
        status = msg.data.strip().lower()
        if status != self.gate_status:
            self.get_logger().info('gate_status: %s' % status)
        self.gate_status = status

    def on_waste(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        picked = self.mission.on_label(msg.data, now)
        if picked is None:
            return
        label, (x, y, yaw) = picked
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.get_logger().error('Nav2 action server "navigate_to_pose" not available; '
                                    'dropping %s goal' % label)
            self.mission.on_result(False, now)
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info('%s -> bin at (%.2f, %.2f, yaw %.2f)' % (label, x, y, yaw))
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(self.on_goal_response)

    # -- Nav2 callbacks -------------------------------------------------
    def on_goal_response(self, fut):
        handle = fut.result()
        now = self.get_clock().now().nanoseconds / 1e9
        if not handle.accepted:
            self.get_logger().error('Nav2 rejected the goal')
            self.last_result = self.mission.on_result(False, now)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        now = self.get_clock().now().nanoseconds / 1e9
        label = self.mission.current_label
        ok = fut.result().status == 4          # action_msgs/GoalStatus.STATUS_SUCCEEDED
        self.mission.on_result(ok, now)
        self.goal_handle = None
        self.get_logger().info('%s trip %s' % (label, 'SUCCEEDED' if ok else 'FAILED'))
        self.state_pub.publish(String(data='%s:%s' % ('SUCCEEDED' if ok else 'FAILED', label)))

    def publish_state(self):
        s = self.mission.state
        if s == 'NAVIGATING':
            s = 'NAVIGATING:%s' % self.mission.current_label
        self.state_pub.publish(String(data=s))


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
