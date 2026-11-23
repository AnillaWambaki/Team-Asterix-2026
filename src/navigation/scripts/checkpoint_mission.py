#!/usr/bin/env python3
"""Visit configured map-frame checkpoints and inspect for waste at each stop."""

import math
import os
import sys
import time

from action_msgs.msg import GoalStatus
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from checkpoint_logic import map_center, yaw_toward  # noqa: E402
from mission_logic import LabelVoter  # noqa: E402


class CheckpointMission(Node):
    def __init__(self):
        super().__init__('checkpoint_mission')
        self.declare_parameter('checkpoint_count', 9)
        self.declare_parameter('inspection_duration', 8.0)
        self.declare_parameter('vote_window', 5)
        self.declare_parameter('votes_needed', 4)
        for i in range(1, int(self.get_parameter('checkpoint_count').value) + 1):
            self.declare_parameter(f'checkpoint_{i}', [0.0, 0.0])

        count = int(self.get_parameter('checkpoint_count').value)
        if count <= 0:
            raise ValueError('checkpoint_count must be positive')
        self.checkpoints = []
        for i in range(1, count + 1):
            point = [float(v) for v in self.get_parameter(f'checkpoint_{i}').value]
            if len(point) != 2 or not all(math.isfinite(v) for v in point):
                raise ValueError(f'checkpoint_{i} must contain finite [x, y] coordinates')
            self.checkpoints.append(tuple(point))

        self.inspection_duration = float(self.get_parameter('inspection_duration').value)
        if not math.isfinite(self.inspection_duration) or self.inspection_duration <= 0:
            raise ValueError('inspection_duration must be positive')
        self.voter = LabelVoter(
            int(self.get_parameter('vote_window').value),
            int(self.get_parameter('votes_needed').value))
        if self.voter.window <= 0 or not 0 < self.voter.needed <= self.voter.window:
            raise ValueError('votes_needed must be between 1 and vote_window')

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.map_center = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(String, '/vision/waste_type', self.on_waste, 10)
        self.state_pub = self.create_publisher(String, '/mission/checkpoint_state', 10)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.index = 0
        self.mode = 'WAITING'
        self.wait_deadline = None
        self.detected_label = None
        self.goal_handle = None
        self.last_wait_log = 0.0
        self.create_timer(0.1, self.tick)
        self.publish_state('WAITING_FOR_MAP')
        self.get_logger().info(
            f'Loaded {count} ordered checkpoints; inspection window '
            f'{self.inspection_duration:.1f} s each')

    def publish_state(self, value):
        self.state_pub.publish(String(data=value))

    def on_map(self, msg):
        origin = msg.info.origin
        q = origin.orientation
        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.map_center = map_center(
            msg.info.width, msg.info.height, msg.info.resolution,
            origin.position.x, origin.position.y, origin_yaw)

    def on_waste(self, msg):
        if self.mode != 'INSPECTING' or self.detected_label is not None:
            return
        label = self.voter.add(msg.data)
        if label is not None:
            self.detected_label = label
            self.get_logger().info(
                f'Checkpoint {self.index + 1}: stable waste classification: {label}')

    def tick(self):
        if self.mode == 'WAITING':
            if self.map_center is None:
                self._log_wait('Waiting for transient-local /map')
                return
            if not self.nav_client.wait_for_server(timeout_sec=0.0):
                self._log_wait('Waiting for Nav2 navigate_to_pose action server')
                return
            self.send_checkpoint()
        elif self.mode == 'INSPECTING' and time.monotonic() >= self.wait_deadline:
            self.finish_inspection()

    def _log_wait(self, message):
        now = time.monotonic()
        if now - self.last_wait_log >= 5.0:
            self.get_logger().info(message)
            self.last_wait_log = now

    def send_checkpoint(self):
        x, y = self.checkpoints[self.index]
        center_x, center_y = self.map_center
        yaw = yaw_toward(x, y, center_x, center_y)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.mode = 'NAVIGATING'
        self.publish_state(f'NAVIGATING:{self.index + 1}')
        self.get_logger().info(
            f'Navigating to checkpoint {self.index + 1}/{len(self.checkpoints)} '
            f'at ({x:.3f}, {y:.3f}), facing map center ({center_x:.3f}, {center_y:.3f})')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        exc = future.exception()
        if exc is not None:
            self.fail(f'Failed to send checkpoint goal: {exc}')
            return
        handle = future.result()
        if not handle.accepted:
            self.fail(f'Nav2 rejected checkpoint {self.index + 1}')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_goal_result)

    def on_goal_result(self, future):
        exc = future.exception()
        if exc is not None:
            self.fail(f'Checkpoint action ended with an error: {exc}')
            return
        result = future.result()
        self.goal_handle = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.fail(f'Navigation to checkpoint {self.index + 1} failed (status {result.status})')
            return
        self.mode = 'INSPECTING'
        self.detected_label = None
        self.voter.clear()
        self.wait_deadline = time.monotonic() + self.inspection_duration
        self.publish_state(f'INSPECTING:{self.index + 1}')
        self.get_logger().info(
            f'Reached checkpoint {self.index + 1}; inspecting for '
            f'{self.inspection_duration:.1f} s')

    def finish_inspection(self):
        result = self.detected_label or 'no_stable_detection'
        self.get_logger().info(f'Checkpoint {self.index + 1} result: {result}')
        self.publish_state(f'RESULT:{self.index + 1}:{result}')
        self.index += 1
        if self.index == len(self.checkpoints):
            self.mode = 'DONE'
            self.publish_state('DONE')
            self.get_logger().info('All checkpoints visited; mission complete')
            return
        self.mode = 'WAITING'

    def fail(self, reason):
        self.mode = 'FAILED'
        self.publish_state(f'FAILED:{self.index + 1}')
        self.get_logger().error(reason)


def main():
    rclpy.init()
    node = CheckpointMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
