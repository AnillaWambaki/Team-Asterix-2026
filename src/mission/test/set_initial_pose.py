#!/usr/bin/env python3
"""Find the robot's heading (and refine x, y) near a known spot by matching the
live scan against the map, then publish it as AMCL's /initialpose.
   python3 set_initial_pose.py X Y [SEARCH_M]     search near a known spot
   python3 set_initial_pose.py global             search the whole map (robot moved by hand)
   python3 set_initial_pose.py global X Y R       ...only within R m of (X, Y)"""
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import LaserScan

GLOBAL = sys.argv[1] == 'global'          # set_initial_pose.py global [X Y R]: search the
REGION = None                             # whole map, or only within R m of (X, Y)
if GLOBAL:
    x0, y0, search = 0.0, 0.0, 0.3
    if len(sys.argv) >= 5:
        REGION = tuple(float(v) for v in sys.argv[2:5])
else:
    x0, y0 = float(sys.argv[1]), float(sys.argv[2])
    search = float(sys.argv[3]) if len(sys.argv) > 3 else 0.3
LASER_X = 0.0515                      # base_footprint -> laser_frame (lidar.xacro)
# Far returns go through doorways into space the map does not cover; past
# ~2.5 m they outweighed the near walls and the global search picked the
# 180-degree mirror of the offload area (0.03 m "fit" for a wrong pose).
MAX_RANGE = 2.5

rclpy.init()
node = rclpy.create_node('set_initial_pose')
maps, scans = [], []
node.create_subscription(OccupancyGrid, '/map', maps.append, QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
node.create_subscription(LaserScan, '/asterixbot/scan_level', scans.append, qos_profile_sensor_data)
for _ in range(100):
    rclpy.spin_once(node, timeout_sec=0.2)
    if maps and len(scans) >= 3:
        break
if not maps or not scans:
    sys.exit('need /map (map_server) and /asterixbot/scan_level - is the cheat_map run up?')
m = maps[-1]
res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
grid = np.array(m.data, np.int16).reshape(m.info.height, m.info.width)
# distance (m) from each cell to the nearest occupied cell - a smooth match score
dist = ndimage.distance_transform_edt(grid <= 50) * res

pts = []
for s in scans[-3:]:
    a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
    r = np.array(s.ranges)
    ok = np.isfinite(r) & (r > s.range_min) & (r < min(s.range_max, MAX_RANGE))
    pts.append(np.stack([LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1))
pts = np.concatenate(pts)
print('map %dx%d, %d scan points' % (m.info.width, m.info.height, len(pts)))


def score(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * pts[:, 0] - s * pts[:, 1]
    wy = y + s * pts[:, 0] + c * pts[:, 1]
    col = ((wx - ox) / res).astype(int)
    row = ((wy - oy) / res).astype(int)
    inside = (col >= 0) & (col < grid.shape[1]) & (row >= 0) & (row < grid.shape[0])
    d = np.full(len(pts), 0.5)
    d[inside] = np.minimum(dist[row[inside], col[inside]], 0.5)
    return float(np.mean(d))          # mean distance of scan points to walls (lower = better)


best = (9.0, x0, y0, 0.0)
if GLOBAL:
    # every open spot (>= 0.15 m from walls, 10 cm grid) x every heading (5 deg)
    free_clear = ndimage.distance_transform_edt((grid >= 0) & (grid <= 50)) * res
    rr, cc = np.nonzero(free_clear >= 0.15)
    keep = (rr % 2 == 0) & (cc % 2 == 0)
    CX, CY = ox + (cc[keep] + 0.5) * res, oy + (rr[keep] + 0.5) * res
    if REGION:
        near = np.hypot(CX - REGION[0], CY - REGION[1]) <= REGION[2]
        CX, CY = CX[near], CY[near]
    print('global search: %d spots x 72 headings' % len(CX))
    for yaw in np.radians(np.arange(0, 360, 5)):
        c, s = math.cos(yaw), math.sin(yaw)
        px = c * pts[:, 0] - s * pts[:, 1]
        py = s * pts[:, 0] + c * pts[:, 1]
        col = ((CX[:, None] + px[None] - ox) / res).astype(int)
        row = ((CY[:, None] + py[None] - oy) / res).astype(int)
        inside = (col >= 0) & (col < grid.shape[1]) & (row >= 0) & (row < grid.shape[0])
        d = np.where(inside, dist[np.clip(row, 0, grid.shape[0] - 1), np.clip(col, 0, grid.shape[1] - 1)], 0.5)
        sc = np.minimum(d, 0.5).mean(1)
        k = int(np.argmin(sc))
        best = min(best, (float(sc[k]), float(CX[k]), float(CY[k]), float(yaw)))
    print('coarse best: (%.2f, %.2f) %.0f deg, %.3f m' % (best[1], best[2], math.degrees(best[3]), best[0]))
    search = 0.15
else:
    for yaw in np.radians(np.arange(0, 360, 3)):              # coarse: heading at the spot
        best = min(best, (score(x0, y0, yaw), x0, y0, yaw))
for step, ang in ((0.05, 3.0), (0.02, 1.0)):                   # refine position + heading
    _, bx, by, byaw = best
    for dx in np.arange(-search, search + 1e-9, step):
        for dy in np.arange(-search, search + 1e-9, step):
            for dyaw in np.radians(np.arange(-ang * 3, ang * 3 + 1e-9, ang)):
                best = min(best, (score(bx + dx, by + dy, byaw + dyaw), bx + dx, by + dy, byaw + dyaw))
    search = step * 3
err, x, y, yaw = best
print('best fit: (%.2f, %.2f) heading %.2f rad (%.0f deg), mean scan-to-wall distance %.3f m'
      % (x, y, yaw, math.degrees(yaw), err))
if err > 0.12:
    print('WARNING: poor match - check the robot is at the spot, or set the pose in RViz')

msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
cov = [0.0] * 36
cov[0] = cov[7] = 0.05 ** 2
cov[35] = math.radians(5) ** 2
msg.pose.covariance = cov
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
for _ in range(15):                                            # until AMCL has seen it
    rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count():
        break
for _ in range(3):
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.3)
print('published /initialpose (AMCL subscribers: %d)' % pub.get_subscription_count())
