#!/usr/bin/env python3
"""Stand-in for Nav2, vision and the ESP32 so the mission tree can be run
without the robot. Every Nav2 action succeeds after `action_time` s; every
goal and hopper command is logged, so the log shows the order of the run.

  ros2 run mission fake_robot.py --ros-args -p waste:=metal -p gate_opens_after:=-1.0
  ros2 launch mission mission.launch.py

Parameters:
  waste             label published on /vision/waste_type
  gate_opens_after  s after the first gate check that the lidar sees it open
                    (-1 = never: the tree must take the ramp)
  ultrasonic_block  s of "obstacle at 0.10 m" on the ultrasonic after the
                    obstacle-zone drive starts (0 = none)
  bin_colour        what /vision/bin_colour reports: 'auto' = the right colour
                    for `waste` (guide: plastic blue, organic green, metal red),
                    or a fixed blue | green | red | none
Also publishes a still robot on /asterixbot/odom and logs zero-velocity
commands on /asterixbot/cmd_vel (the controlled stop) once as STOP.
"""

import math
import time

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Float32, String

BIN_COLOURS = {'plastic': 'blue', 'organic': 'green', 'metal': 'red'}


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_robot')
        self.declare_parameter('waste', 'metal')
        self.declare_parameter('gate_opens_after', 1.0)
        self.declare_parameter('ultrasonic_block', 0.0)
        self.declare_parameter('action_time', 0.3)
        self.declare_parameter('bin_colour', 'auto')
        cb = ReentrantCallbackGroup()
        for action_type, name in ((NavigateToPose, 'navigate_to_pose'), (Spin, 'spin'),
                                  (DriveOnHeading, 'drive_on_heading'), (BackUp, 'backup')):
            ActionServer(self, action_type, name, self._make_exec(name, action_type),
                         callback_group=cb)
        self.waste_pub = self.create_publisher(String, '/vision/waste_type', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/asterixbot/scan',
                                              qos_profile_sensor_data)
        self.us_pub = self.create_publisher(Range, '/asterixbot/ultrasonic',
                                            qos_profile_sensor_data)
        self.create_subscription(Float32, '/asterixbot/hopper_angle',
                                 lambda m: self.get_logger().info('HOPPER %.0f' % m.data), 10)
        self.create_subscription(Float32, '/asterixbot/ultrasonic_pan',
                                 lambda m: self.get_logger().info('US_PAN %.0f' % m.data), 10)
        self.create_subscription(Float32, '/asterixbot/ultrasonic_stop_cm',
                                 lambda m: self.get_logger().info('US_STOP %.0f' % m.data), 10)
        self.bin_pub = self.create_publisher(String, '/vision/bin_colour', 10)
        self.odom_pub = self.create_publisher(Odometry, '/asterixbot/odom', 10)
        self.stop_logged = False
        self.create_subscription(TwistStamped, '/asterixbot/cmd_vel', self._cmd, 10)
        self.gate_first_seen = None
        self.zone_started = None
        self.create_timer(0.5, self._vision)
        self.create_timer(0.1, self._sensors)

    def _make_exec(self, name, action_type):
        def execute(goal_handle):
            g = goal_handle.request
            if name == 'navigate_to_pose':
                p = g.pose.pose
                yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
                detail = '(%.2f, %.2f, %.2f)' % (p.position.x, p.position.y, yaw)
                # first goal into the obstacle zone / to the gate (test_params.yaml)
                if p.position.x == 9.0 and self.zone_started is None:
                    self.zone_started = time.monotonic()
                if p.position.x == 11.0 and self.gate_first_seen is None:
                    self.gate_first_seen = time.monotonic()
            elif name == 'spin':
                detail = 'yaw %.2f' % g.target_yaw
            else:
                detail = '%.2f m' % g.target.x
            self.get_logger().info('ACTION %s %s' % (name, detail))
            end = time.monotonic() + self.get_parameter('action_time').value
            while time.monotonic() < end:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.get_logger().info('CANCELED %s' % name)
                    return action_type.Result()
                time.sleep(0.02)
            goal_handle.succeed()
            return action_type.Result()
        return execute

    def _vision(self):
        waste = self.get_parameter('waste').value
        self.waste_pub.publish(String(data=waste))
        colour = self.get_parameter('bin_colour').value
        self.bin_pub.publish(String(data=BIN_COLOURS.get(waste, 'none') if colour == 'auto'
                                    else colour))

    def _cmd(self, msg):
        t = msg.twist
        if not self.stop_logged and t.linear.x == 0.0 and t.angular.z == 0.0:
            self.stop_logged = True
            self.get_logger().info('STOP (zero velocity commanded)')

    def _sensors(self):
        now = time.monotonic()
        opens = self.get_parameter('gate_opens_after').value
        closed = self.gate_first_seen is not None and (
            opens < 0 or now - self.gate_first_seen < opens)
        scan = LaserScan()
        scan.header.frame_id = 'laser_frame'
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.angle_min, scan.angle_max = -math.pi, math.pi
        scan.angle_increment = 2 * math.pi / 360
        scan.range_min, scan.range_max = 0.12, 12.0
        scan.ranges = [0.4 if closed and abs(-math.pi + i * scan.angle_increment) < 0.2 else 3.0
                       for i in range(360)]
        self.scan_pub.publish(scan)

        block = self.get_parameter('ultrasonic_block').value
        r = Range()
        r.header.stamp = scan.header.stamp
        r.min_range, r.max_range = 0.02, 4.0
        r.range = 0.10 if (self.zone_started is not None and
                           now - self.zone_started < block) else 1.5
        self.us_pub.publish(r)

        odom = Odometry()                # the fake robot is always still
        odom.header.stamp = scan.header.stamp
        odom.header.frame_id = 'odom'
        self.odom_pub.publish(odom)


def main():
    rclpy.init()
    node = FakeRobot()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
