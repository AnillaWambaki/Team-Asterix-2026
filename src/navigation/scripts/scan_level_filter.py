#!/usr/bin/env python3
"""
Removes the floor hits a tilted lidar sees on the ramps.

The scan plane sits ~0.25 m above the floor. On the 7-degree ramps the whole
robot pitches, the scan plane tilts with it and meets the floor at
h / tan(tilt) (~2 m at 7 deg) - those returns look like walls and drag AMCL
off (seen in sim as a 0.25 m error at the top of the right-hand ramp).

This republishes /asterixbot/scan as /asterixbot/scan_level with every beam
beyond `safety * h / tan(tilt)` blanked (set to +inf, which AMCL treats as
"no return"), where tilt = max(|roll|, |pitch|) from the IMU, less its level-ground
offset (imu_roll_offset_deg / imu_pitch_offset_deg). Level scans
pass through untouched.

Shortening instead of dropping tilted scans matters: AMCL only applies
motion when a scan arrives, so dropping ~5 s of ramp scans made it apply one
big odometry jump afterwards, scatter its particles and sometimes settle in
the wrong place (0.56 m / 22 deg in sim). Nearby walls are still valid while
tilted, so AMCL keeps updating the whole way up the ramp.

It also blanks returns from the robot itself: on the real robot the lidar
sees parts of the chassis ~0.2 m behind it in every scan. The costmaps read
this topic, and those hits sat inside the footprint, so the robot was always
"in collision" - the planner failed from every start pose and Spin aborted.
Any beam ending inside the footprint (+ self_margin) is set to NaN (not +inf:
the costmaps treat +inf as "clear to max range", but nothing is seen past
the robot's own body).
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan


class ScanLevelFilter(Node):

    def __init__(self):
        super().__init__('scan_level_filter')
        # base_footprint -> laser_frame height (lidar.xacro + wheel radius)
        self.declare_parameter('scan_height', 0.25)
        # keep beams up to this fraction of the floor-hit distance
        self.declare_parameter('safety', 0.8)
        # below this tilt the scan is passed through unchanged
        self.declare_parameter('min_tilt_deg', 1.0)
        # IMU reading on level ground (mounting offset), subtracted before the
        # tilt check. Measured on the real robot at rest on flat floor
        # (200 samples, sd < 0.03 deg); without it every level scan was cut at
        # ~2.8 m and AMCL lost the far walls. Re-measure if the IMU is remounted.
        self.declare_parameter('imu_roll_offset_deg', 2.17)
        self.declare_parameter('imu_pitch_offset_deg', -4.08)
        # an IMU older than this is treated as unknown -> scans pass through
        self.declare_parameter('imu_timeout', 0.5)
        # Robot outline in base_footprint (= nav2_params.yaml footprint) and
        # the lidar's position in it (lidar.xacro laser_joint; yaw 0).
        self.declare_parameter('footprint_x', [-0.135, 0.12])
        self.declare_parameter('footprint_y', [-0.15, 0.15])
        self.declare_parameter('laser_x', 0.0515)
        self.declare_parameter('self_margin', 0.03)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.h = float(p('scan_height'))
        self.safety = float(p('safety'))
        self.min_tilt = math.radians(float(p('min_tilt_deg')))
        self.imu_timeout = float(p('imu_timeout'))
        self.roll0 = math.radians(float(p('imu_roll_offset_deg')))
        self.pitch0 = math.radians(float(p('imu_pitch_offset_deg')))
        m = float(p('self_margin'))
        fx, fy = p('footprint_x'), p('footprint_y')
        self.box = (fx[0] - m, fx[1] + m, fy[0] - m, fy[1] + m)
        self.laser_x = float(p('laser_x'))
        self.self_masked = 0

        self.tilt = 0.0
        self.imu_stamp = None
        self.trimmed = 0
        self.total = 0
        self.pub = self.create_publisher(LaserScan, 'scan_level', qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)

    def on_imu(self, msg):
        q = msg.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.tilt = max(abs(roll - self.roll0), abs(pitch - self.pitch0))
        self.imu_stamp = self.get_clock().now()

    def on_scan(self, msg):
        self.total += 1
        fresh = (self.imu_stamp is not None and
                 (self.get_clock().now() - self.imu_stamp).nanoseconds * 1e-9 < self.imu_timeout)
        if fresh and self.tilt > self.min_tilt:
            limit = self.safety * self.h / math.tan(self.tilt)
            msg.ranges = [r if r <= limit else math.inf for r in msg.ranges]
            self.trimmed += 1
        msg.ranges = self.mask_self(msg)
        self.pub.publish(msg)

    def mask_self(self, msg):
        x0, x1, y0, y1 = self.box
        ranges = list(msg.ranges)
        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            x = self.laser_x + r * math.cos(a)
            y = r * math.sin(a)
            if x0 <= x <= x1 and y0 <= y <= y1:
                ranges[i] = math.nan
                self.self_masked += 1
        return ranges

    def report(self):
        if self.trimmed:
            self.get_logger().info(
                f'{self.trimmed}/{self.total} scans range-limited for tilt (last 10 s)')
        if self.self_masked:
            self.get_logger().info(
                f'{self.self_masked} self-hit returns masked (last 10 s)')
        self.trimmed = self.total = self.self_masked = 0


def main():
    rclpy.init()
    node = ScanLevelFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
