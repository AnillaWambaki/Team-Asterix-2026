#!/usr/bin/env python3
"""Show a mission config's checkpoints in RViz.

Publishes /mission/checkpoints (visualization_msgs/MarkerArray, latched) in the
map frame: a coloured disc + heading arrow + label per checkpoint, with the same
colours as pick_test_points.py's picture. In RViz: Add -> By topic ->
/mission/checkpoints -> MarkerArray (Durability Policy: Transient Local).

  python3 show_checkpoints.py [config.yaml]     default: config/mission_test.yaml
"""
import math
import os
import sys

import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'config', 'mission_test.yaml')
if not os.path.exists(path):
    path = os.path.join(HERE, '..', 'config', path)
p = yaml.safe_load(open(path))['mission_tree']['ros__parameters']

COL = {'classify': (0.9, 0.55, 0.0), 'loading': (0.63, 0.35, 0.12), 'obstacle_zone_exit': (0.5, 0.5, 0.5),
       'gate': (0.9, 0.8, 0.0), 'ramp': (0.8, 0.0, 0.8), 'offload.plastic': (0.15, 0.3, 0.9),
       'offload.organic': (0.15, 0.65, 0.15), 'offload.metal': (0.85, 0.1, 0.1), 'finish': (0.1, 0.1, 0.1)}
points = []                                          # (label, [x, y, yaw], colour)


def add(label, pose, col):
    if isinstance(pose, list) and len(pose) == 3:
        points.append((label, pose, col))


add('classify', p.get('classify_pose'), COL['classify'])
for w in ('metal', 'plastic', 'organic'):
    add('load ' + w, p.get('loading', {}).get(w), COL['loading'])
add('obstacle exit', p.get('obstacle_zone_exit'), COL['obstacle_zone_exit'])
add('gate approach', p.get('gate_approach'), COL['gate'])
add('gate through', p.get('gate_through'), COL['gate'])
ramp = p.get('ramp_route', [])
for i in range(len(ramp) // 3):
    add('ramp %d' % (i + 1), ramp[i * 3:i * 3 + 3], COL['ramp'])
for w in ('plastic', 'organic', 'metal'):
    add('offload ' + w, p.get('offload', {}).get(w), COL['offload.' + w])
add('finish', p.get('finish'), COL['finish'])
# configs list loading/offload even when their stages are skipped - show only what runs
stages = p.get('stages')
if stages:
    keep = {'classify': 'classify', 'load': 'loading', 'obstacle': 'obstacles', 'gate': 'gate',
            'ramp': 'gate', 'offload': 'offload', 'finish': 'finish'}
    points = [pt for pt in points if keep.get(pt[0].split()[0]) in stages]

rclpy.init()
node = rclpy.create_node('show_checkpoints')
pub = node.create_publisher(MarkerArray, '/mission/checkpoints', QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
arr = MarkerArray()
clear = Marker()
clear.action = Marker.DELETEALL
arr.markers.append(clear)
for i, (label, (x, y, yaw), (r, g, b)) in enumerate(points):
    stamp = node.get_clock().now().to_msg()
    disc = Marker(type=Marker.CYLINDER, action=Marker.ADD, ns='checkpoint', id=i)
    disc.header.frame_id, disc.header.stamp = 'map', stamp
    disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, 0.02
    disc.pose.orientation.w = 1.0
    disc.scale.x, disc.scale.y, disc.scale.z = 0.2, 0.2, 0.04
    disc.color.r, disc.color.g, disc.color.b, disc.color.a = r, g, b, 0.9
    arrow = Marker(type=Marker.ARROW, action=Marker.ADD, ns='heading', id=i)
    arrow.header = disc.header
    arrow.points = [Point(x=x, y=y, z=0.06),
                    Point(x=x + 0.3 * math.cos(yaw), y=y + 0.3 * math.sin(yaw), z=0.06)]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.03, 0.07, 0.08
    arrow.color = disc.color
    text = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns='label', id=i)
    text.header = disc.header
    text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.3
    text.pose.orientation.w = 1.0
    text.scale.z = 0.12
    text.color.r = text.color.g = text.color.b = text.color.a = 1.0
    text.text = label
    arr.markers += [disc, arrow, text]
pub.publish(arr)
print('published %d checkpoints from %s on /mission/checkpoints' % (len(points), os.path.basename(path)))
try:
    rclpy.spin(node)                                  # stay up so late subscribers get them
except KeyboardInterrupt:
    pass
