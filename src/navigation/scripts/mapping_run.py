#!/usr/bin/env python3
"""
Timed mapping phase for the gamefield.

Runs alongside slam_toolbox (launch_sim.launch.py, or
asterixbot_bringup.launch.py slam:=true on the robot) and:

  1. waits until SLAM is up (map -> base_footprint TF exists),
  2. starts a countdown of `duration` seconds (default 180 = the 3-minute
     mapping phase), logging the remaining time,
  3. optionally drives a pre-planned route itself (autodrive:=true, used in
     simulation) - otherwise you drive with teleop and it only keeps time,
  4. `save_margin` seconds before the deadline, stops the robot and saves
     the map: <map_path>.pgm/.yaml (nav2 map_server format) and
     <map_path>.posegraph/.data (slam_toolbox, for localization mode).

The map is saved from the node's own /map subscription, so it does not
depend on map_saver_cli being installed or on slam_toolbox's working dir.
"""

import math
import os

import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SerializePoseGraph
from tf2_ros import Buffer, TransformException, TransformListener


class MappingRun(Node):

    def __init__(self):
        super().__init__('mapping_run')

        self.declare_parameter('duration', 240.0)
        self.declare_parameter('save_margin', 5.0)
        self.declare_parameter(
            'map_path',
            os.path.expanduser('~/RDJ-2026/src/navigation/maps/gamefield'))
        self.declare_parameter('autodrive', False)
        self.declare_parameter('route_file', '')
        # Slow enough for skid-steer odometry + SLAM to keep up; the
        # 22.7 m sim route still finishes well inside 3 minutes.
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('lookahead', 0.2)
        self.declare_parameter('stop_distance', 0.22)
        # side clearance (from laser_frame) below which it steers away
        self.declare_parameter('side_clearance', 0.2)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('cmd_vel_topic', '/asterixbot/cmd_vel')
        self.declare_parameter('scan_topic', '/asterixbot/scan')

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.duration = float(p('duration'))
        self.save_margin = float(p('save_margin'))
        self.map_path = os.path.expanduser(p('map_path'))
        self.autodrive = bool(p('autodrive'))
        self.v_max = float(p('linear_speed'))
        self.w_max = float(p('max_angular_speed'))
        self.lookahead = float(p('lookahead'))
        self.stop_distance = float(p('stop_distance'))
        self.side_clearance = float(p('side_clearance'))
        self.map_frame = p('map_frame')
        self.base_frame = p('base_frame')

        self.route = []
        if self.autodrive:
            route_file = p('route_file')
            if not route_file:
                raise RuntimeError('autodrive:=true needs route_file:=<yaml>')
            with open(os.path.expanduser(route_file)) as f:
                self.route = [tuple(pt) for pt in yaml.safe_load(f)['waypoints']]
            self.get_logger().info(f'Loaded {len(self.route)} route waypoints')
        self.route_idx = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(TwistStamped, p('cmd_vel_topic'), 10)

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.latest_map = None
        self.create_subscription(OccupancyGrid, 'map', self.on_map, map_qos)
        self.front_clearance = math.inf
        self.left_clearance = math.inf
        self.right_clearance = math.inf
        self.rear_clearance = math.inf
        self.create_subscription(LaserScan, p('scan_topic'), self.on_scan, 10)
        self.serialize_cli = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

        self.recover_until = None
        self.recover_turn = 0.0
        self.progress_pose = None
        self.progress_time = None
        self.start_time = None
        self.last_announce = None
        self.done = False
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info('Waiting for SLAM (map -> base_footprint)...')

    # ---------------------------------------------------------------- inputs
    def on_map(self, msg):
        self.latest_map = msg

    def on_scan(self, msg):
        # Closest return per sector (laser_frame faces forward, same as
        # base_link): front +-35 deg, left/right 35-145 deg, rear beyond.
        front = left = right = rear = math.inf
        for i, r in enumerate(msg.ranges):
            if not (msg.range_min < r < msg.range_max):
                continue
            a = math.degrees(msg.angle_min + i * msg.angle_increment)
            if abs(a) <= 35:
                front = min(front, r)
            elif 35 < a <= 145:
                left = min(left, r)
            elif -145 <= a < -35:
                right = min(right, r)
            else:
                rear = min(rear, r)
        self.front_clearance, self.left_clearance = front, left
        self.right_clearance, self.rear_clearance = right, rear

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    # ------------------------------------------------------------------ loop
    def tick(self):
        if self.done:
            return
        pose = self.robot_pose()
        now = self.get_clock().now()
        if self.start_time is None:
            if pose is None:
                return
            self.start_time = now
            self.get_logger().info(
                f'MAPPING PHASE STARTED - {self.duration:.0f} s, map will be saved '
                f'{self.save_margin:.0f} s before the end to {self.map_path}.*')

        elapsed = (now - self.start_time).nanoseconds * 1e-9
        remaining = self.duration - elapsed
        announce = int(remaining // 15) if remaining > 10 else int(remaining)
        if announce != self.last_announce:
            self.last_announce = announce
            where = f' | pose ({pose[0]:.2f}, {pose[1]:.2f})' if pose else ''
            prog = (f' | waypoint {self.route_idx}/{len(self.route)}'
                    if self.autodrive else '')
            self.get_logger().info(f'{max(remaining, 0):5.0f} s left{where}{prog}')

        if remaining <= self.save_margin:
            self.finish('time is up')
            return

        if self.autodrive and pose is not None:
            self.drive(pose)

    def drive(self, pose):
        x, y, yaw = pose
        now = self.get_clock().now()

        # Recovery in progress: back away from whatever we're wedged on.
        if self.recover_until is not None:
            if now < self.recover_until:
                v = -0.1 if self.rear_clearance > 0.25 else 0.0
                self.publish(v, self.recover_turn)
                return
            self.recover_until = None
            self.progress_pose, self.progress_time = (x, y, yaw), now

        # Stuck detection: commanded motion but < 3 cm / 0.15 rad of real
        # (SLAM) progress in 4 s -> back up for 1.5 s turning away from the
        # closer side, then carry on.
        if self.progress_pose is None:
            self.progress_pose, self.progress_time = (x, y, yaw), now
        moved = math.dist((x, y), self.progress_pose[:2])
        turned = abs(math.atan2(math.sin(yaw - self.progress_pose[2]),
                                math.cos(yaw - self.progress_pose[2])))
        if moved > 0.03 or turned > 0.15:
            self.progress_pose, self.progress_time = (x, y, yaw), now
        elif (now - self.progress_time) > Duration(seconds=4.0):
            self.recover_turn = -0.6 if self.left_clearance < self.right_clearance else 0.6
            self.recover_until = now + Duration(seconds=1.5)
            self.get_logger().warn(
                f'Stuck at ({x:.2f}, {y:.2f}) - backing off (waypoint {self.route_idx})')
            return

        if self.route_idx >= len(self.route):
            self.stop()
            self.finish('route complete')
            return

        # advance past waypoints we're already close to, then aim at the
        # first one at least `lookahead` away (pure pursuit)
        while (self.route_idx < len(self.route) - 1 and
               math.dist((x, y), self.route[self.route_idx]) < self.lookahead):
            self.route_idx += 1
        tx, ty = self.route[self.route_idx]
        if (self.route_idx == len(self.route) - 1 and
                math.dist((x, y), (tx, ty)) < 0.1):
            self.route_idx += 1
            return

        err = math.atan2(ty - y, tx - x) - yaw
        err = math.atan2(math.sin(err), math.cos(err))
        w = 2.5 * err
        # keep off the side walls: the wheels stick out past the lidar's
        # view, so a wall brushing the side is invisible to the front check
        if self.left_clearance < self.side_clearance:
            w -= 1.5 * (self.side_clearance - self.left_clearance) / self.side_clearance
        if self.right_clearance < self.side_clearance:
            w += 1.5 * (self.side_clearance - self.right_clearance) / self.side_clearance
        w = max(-self.w_max, min(self.w_max, w))
        # turn in place for big heading errors, slow down for medium ones
        v = self.v_max * max(0.0, math.cos(err)) ** 3 if abs(err) < math.radians(60) else 0.0
        if self.front_clearance < self.stop_distance:
            v = 0.0
        self.publish(v, w)

    # ---------------------------------------------------------------- output
    def publish(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = v
        msg.twist.angular.z = w
        self.cmd_pub.publish(msg)

    def stop(self):
        self.publish(0.0, 0.0)

    def finish(self, why):
        self.done = True
        self.stop()
        self.get_logger().info(f'Stopping ({why}) - saving map...')
        os.makedirs(os.path.dirname(self.map_path) or '.', exist_ok=True)
        if self.latest_map is None:
            self.get_logger().error('No /map received - nothing saved!')
        else:
            self.save_map(self.latest_map)
        if self.serialize_cli.wait_for_service(timeout_sec=2.0):
            req = SerializePoseGraph.Request()
            req.filename = self.map_path
            fut = self.serialize_cli.call_async(req)
            fut.add_done_callback(lambda f: self.get_logger().info(
                f'Pose graph saved: {self.map_path}.posegraph'))
        else:
            self.get_logger().warn('slam_toolbox serialize_map service not available')
        self.create_timer(3.0, lambda: rclpy.shutdown())

    def save_map(self, m):
        # Same trinary encoding/thresholds as nav2 map_saver_cli
        w, h = m.info.width, m.info.height
        occ_th, free_th = 65, 25
        pixels = bytearray(w * h)
        for row in range(h):
            src = (h - 1 - row) * w  # pgm is top-down, OccupancyGrid bottom-up
            for col in range(w):
                c = m.data[src + col]
                pixels[row * w + col] = 205 if c < 0 else (0 if c >= occ_th else (254 if c <= free_th else 205))
        with open(self.map_path + '.pgm', 'wb') as f:
            f.write(f'P5\n# CREATOR: asterixbot mapping_run {m.info.resolution:.3f} m/pix\n'
                    f'{w} {h}\n255\n'.encode())
            f.write(pixels)
        o = m.info.origin
        oyaw = math.atan2(2 * (o.orientation.w * o.orientation.z), 1 - 2 * o.orientation.z ** 2)
        with open(self.map_path + '.yaml', 'w') as f:
            yaml.safe_dump({
                'image': os.path.basename(self.map_path) + '.pgm',
                'mode': 'trinary',
                'resolution': float(m.info.resolution),
                'origin': [float(o.position.x), float(o.position.y), float(oyaw)],
                'negate': 0,
                'occupied_thresh': 0.65,
                'free_thresh': 0.25,
            }, f, sort_keys=False)
        known = sum(1 for c in m.data if c >= 0)
        self.get_logger().info(
            f'Map saved: {self.map_path}.pgm/.yaml ({w}x{h} @ {m.info.resolution:.3f} m, '
            f'{known * m.info.resolution ** 2:.1f} m^2 explored)')


def main():
    rclpy.init()
    node = MappingRun()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
