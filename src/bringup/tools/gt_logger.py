#!/usr/bin/env python3
"""
Logs Gazebo ground truth next to the robot's own estimates, 5 Hz, to CSV:

  map -> base_footprint   (AMCL, or slam_toolbox while mapping)
  odom -> base_footprint  (EKF)
  /asterixbot/wheel_odom  (raw diff_drive_controller odometry)

Needs the ground-truth bridge running (the run_*.sh scripts start it):
  ros2 run ros_gz_bridge parameter_bridge \
      /world/gamefield/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V

  python3 gt_logger.py /tmp/run.csv
Analyse with analyze_log.py.
"""

import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/gt_log.csv'
    rclpy.init()
    n = Node('gt_logger')
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    st = {}
    buf = Buffer()
    TransformListener(buf, n)

    def on_gt(m):
        # the bridge drops entity names; entry 0 is the only dynamic model
        t = m.transforms[0]
        q, tr = t.transform.rotation, t.transform.translation
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        st['g'] = (tr.x, tr.y, yaw(q), pitch)

    def on_wheel(m):
        p = m.pose.pose
        st['w'] = (p.position.x, p.position.y, yaw(p.orientation))

    n.create_subscription(TFMessage, '/world/gamefield/dynamic_pose/info', on_gt, 10)
    n.create_subscription(Odometry, '/asterixbot/wheel_odom', on_wheel, 10)
    f = open(out, 'w')
    f.write('t,gx,gy,gyaw,gpitch,ax,ay,ayaw,ex,ey,eyaw,wx,wy,wyaw\n')
    f.flush()

    def tick():
        if 'g' not in st or 'w' not in st:
            return
        try:
            a = buf.lookup_transform('map', 'base_footprint', Time())
            e = buf.lookup_transform('odom', 'base_footprint', Time())
        except Exception:
            return
        row = (n.get_clock().now().nanoseconds * 1e-9, *st['g'],
               a.transform.translation.x, a.transform.translation.y, yaw(a.transform.rotation),
               e.transform.translation.x, e.transform.translation.y, yaw(e.transform.rotation),
               *st['w'])
        f.write(','.join('%.4f' % v for v in row) + '\n')
        f.flush()

    n.create_timer(0.2, tick)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
