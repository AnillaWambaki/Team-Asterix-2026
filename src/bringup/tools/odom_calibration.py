#!/usr/bin/env python3
"""
Skid-steer odometry calibration in simulation: spins and drives the robot
and compares /asterixbot/wheel_odom with Gazebo ground truth. The yaw ratio
is what wheel_separation_multiplier in my_controllers.yaml should be
multiplied by (1.22 was measured this way).

Start the sim first (any spawn with ~1 m free around it), e.g.
  ros2 launch bringup launch_sim.launch.py gui:=false slam:=false \
      spawn_x:=0.3 spawn_y:=0.9 spawn_yaw:=0.0
then: python3 odom_calibration.py

On the real robot do the same by hand: spin a measured number of turns and
compare with the yaw in /asterixbot/wheel_odom.
"""

import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def main():
    rclpy.init()
    n = Node('odom_calibration')
    pub = n.create_publisher(TwistStamped, '/asterixbot/cmd_vel', 10)
    od = {}

    def cb(m):
        q = m.pose.pose.orientation
        od.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                  yaw=2 * math.atan2(q.z, q.w))
    n.create_subscription(Odometry, '/asterixbot/wheel_odom', cb, 10)

    def gz():
        o = subprocess.run(['gz', 'model', '-m', 'asterixbot', '-p'],
                           capture_output=True, text=True).stdout.split('\n')
        xyz = list(map(float, o[6].strip().strip('[]').split()))
        rpy = list(map(float, o[7].strip().strip('[]').split()))
        return xyz[0], xyz[1], rpy[2]

    def drive(v, w, secs):
        t = time.time()
        while time.time() - t < secs:
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
            pub.publish(m)
            rclpy.spin_once(n, timeout_sec=0.05)

    wrap = lambda a: math.atan2(math.sin(a), math.cos(a))  # noqa: E731

    def measure(v, w, secs):
        g0, o0 = gz(), dict(od)
        gy = oy = 0.0
        pg, po = g0[2], o0['yaw']
        t = time.time()
        while time.time() - t < secs:
            drive(v, w, 0.5)
            g = gz()
            gy += wrap(g[2] - pg)
            pg = g[2]
            oy += wrap(od['yaw'] - po)
            po = od['yaw']
        drive(0, 0, 1.5)
        g = gz()
        gy += wrap(g[2] - pg)
        oy += wrap(od['yaw'] - po)
        return gy, oy, math.dist(g0[:2], g[:2]), math.dist((o0['x'], o0['y']), (od['x'], od['y']))

    while not od:
        rclpy.spin_once(n, timeout_sec=0.2)
    for w in (0.8, -0.8, 1.2):
        gy, oy, _, _ = measure(0, w, 6)
        print(f'spin w={w:+.1f}: true yaw {gy:.2f}, odom yaw {oy:.2f}, ratio odom/true {oy / gy:.2f}')
    _, _, gd, odd = measure(0.2, 0, 5)
    print(f'straight 0.2 m/s: true {gd:.2f} m, odom {odd:.2f} m, ratio {odd / gd:.2f}')
    _, _, gd, odd = measure(-0.2, 0, 5)
    print(f'reverse:          true {gd:.2f} m, odom {odd:.2f} m, ratio {odd / gd:.2f}')


if __name__ == '__main__':
    main()
