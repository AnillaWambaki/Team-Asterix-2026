"""ROS-free helpers for ordered map-frame checkpoint navigation."""

import math


def map_center(width, height, resolution, origin_x, origin_y, origin_yaw):
    """Return the map-grid center in the map frame."""
    if width <= 0 or height <= 0 or resolution <= 0:
        raise ValueError('map dimensions and resolution must be positive')
    local_x = width * resolution / 2.0
    local_y = height * resolution / 2.0
    c = math.cos(origin_yaw)
    s = math.sin(origin_yaw)
    return origin_x + c * local_x - s * local_y, origin_y + s * local_x + c * local_y


def yaw_toward(x, y, target_x, target_y):
    """Return planar yaw that faces from (x, y) toward the target."""
    dx = target_x - x
    dy = target_y - y
    if math.isclose(dx, 0.0, abs_tol=1e-12) and math.isclose(dy, 0.0, abs_tol=1e-12):
        return 0.0
    return math.atan2(dy, dx)
