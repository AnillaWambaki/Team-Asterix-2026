#!/usr/bin/env python3
"""
Wheel-slip manoeuvre for run_slip_test.sh: from the (0.3, 0.3) spawn facing
+x, drive into the wall 0.5 m ahead and keep pushing so the wheels spin in
place (what sand does on the ramps), then reverse, turn and drive away.
Wheel odometry reports ~1 m of travel that never happened.
"""

import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node


def main():
    rclpy.init()
    n = Node('slip_drive')
    pub = n.create_publisher(TwistStamped, '/asterixbot/cmd_vel', 10)

    def run(label, v, w, secs):
        print(label, flush=True)
        t = time.time()
        while time.time() - t < secs:
            m = TwistStamped()
            m.header.stamp = n.get_clock().now().to_msg()
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
            pub.publish(m)
            rclpy.spin_once(n, timeout_sec=0.05)

    time.sleep(1)
    run('approach wall', 0.2, 0.0, 3.5)
    run('SLIP: pushing into the wall, wheels spinning', 0.3, 0.0, 8)
    run('reverse', -0.2, 0.0, 3)
    run('turn around', 0.0, 1.0, 4)
    run('drive away', 0.2, 0.0, 4)
    run('stop', 0, 0, 2)


if __name__ == '__main__':
    main()
