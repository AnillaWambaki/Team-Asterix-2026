#!/usr/bin/env python3
"""Capture station poses from RViz, including yaw, ready to paste into
config/stations.yaml.

    ros2 run navigation record_station.py

Then in RViz:
  * "2D Goal Pose"  - click the spot and DRAG in the direction the robot should
    face. This is the one to use: it records x, y AND yaw.
  * "Publish Point" - a plain click. Records x and y, leaves yaw 0.0.

Each click prints a line you can paste straight into stations.yaml. Use it for
the onload and offload stations, and for the spot where the camera sees the
waste best - park the robot there, read its pose off this tool, and that is your
detection point.
"""

import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

NAMES = ['onload_metal', 'onload_organic', 'onload_plastic',
         'offload_metal', 'offload_organic', 'offload_plastic',
         'obstacle_point', 'gate_point', 'detect_point']


class Recorder(Node):
    def __init__(self):
        super().__init__('record_station')
        self.n = 0
        self.create_subscription(PoseStamped, '/goal_pose', self.on_pose, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
        self.get_logger().info(
            'listening. Use RViz "2D Goal Pose" (click AND DRAG) for x/y/yaw, or '
            '"Publish Point" for x/y only.')

    def label(self):
        name = NAMES[self.n] if self.n < len(NAMES) else 'station_%d' % (self.n + 1)
        self.n += 1
        return name

    def emit(self, frame, x, y, yaw, how):
        if frame != 'map':
            self.get_logger().warn(
                'click was in frame %r, not "map" - set RViz Fixed Frame to map or the '
                'numbers will not match your stations file' % frame)
        print('    %-16s [%9.6f, %9.6f, %7.4f]   # %s, yaw %.1f deg'
              % (self.label() + ':', x, y, yaw, how, math.degrees(yaw)), flush=True)

    def on_pose(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.emit(msg.header.frame_id, msg.pose.position.x, msg.pose.position.y,
                  yaw, '2D Goal Pose')

    def on_point(self, msg):
        self.emit(msg.header.frame_id, msg.point.x, msg.point.y, 0.0,
                  'Publish Point - YAW NOT SET')


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
