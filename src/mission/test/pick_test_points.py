#!/usr/bin/env python3
"""Lay out every mission checkpoint on the live SLAM map -> config/mission_test.yaml.

Instead of clicking points in RViz: reads /map (or a saved map) and the robot's pose (map ->
base_footprint) and places, in route order,
  classify (screen)                  loading.metal / .plastic / .organic
  obstacle_zone_exit                 gate_approach -> gate_through (+ ramp detour)
  offload.plastic (BLUE) / .organic (GREEN) / .metal (RED)      finish
each on free floor the robot can reach from where it stands (through gaps it
fits through), as far from walls / unknown space as possible, and at least
`--spacing` m from every other point. Many randomised layouts are tried; the
one whose tightest point is most open wins. Headings follow the route; the
gate approach faces the gate.

  python3 pick_test_points.py              # print + write the yaml + ~/map_points.png
  python3 pick_test_points.py --dry-run    # print only
Then restart only the tree (SLAM keeps its map):  pkill -INT -f lib/mission/mission_tree.py
(in robot.launch.py's wait mode it restarts itself and reads the new file).
"""
import argparse
import math
import os
import struct
import sys
import zlib

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.normpath(os.path.join(HERE, '..', 'config', 'mission_test.yaml'))
# m: a cell is passable if it is at least this far from walls / unknown. Nav2's own
# limit is the footprint's half-width 0.13 + 0.01 padding; 0.18 leaves a little margin
# so doorways count, while the checkpoints themselves still keep --min-clear.
PASS_CLEAR = 0.18
# m: open space at least this far from walls counts as part of a "room"; rooms are
# split apart where they narrow (doorways, corridors). Rooms under ROOM_MIN_M2 are ignored.
ROOM_CLEAR = 0.35
ROOM_MIN_M2 = 0.5

# (name, anchor, min m, max m): placed in this order, distance measured from the anchor
# ('start', a previous point, or the mean of several). Distinct from all others by --spacing.
# With several rooms, GROUPS of slots go to different rooms (see layout()).
SLOTS = [
    ('classify',       'start',                 0.8, 2.5),
    ('loading.metal',  'classify',              0.6, 2.0),
    ('loading.plastic', 'loading.metal',        0.6, 1.0),   # zones side by side
    ('loading.organic', 'loading.plastic',      0.6, 1.0),
    ('obstacle_zone_exit', 'loading.*',         0.8, 2.5),
    ('gate_approach',  'obstacle_zone_exit',    0.6, 2.0),
    ('gate_through',   'gate_approach',         0.8, 1.6),
    ('ramp',           'gate_approach',         0.8, 2.5),   # the detour if the "gate" stays shut
    ('offload.plastic', 'gate_through',         0.6, 2.0),
    ('offload.organic', 'offload.plastic',      0.6, 1.0),   # sections side by side
    ('offload.metal',  'offload.organic',       0.6, 1.0),
    ('finish',         'offload.*',             0.8, 2.5),
]
# slot index ranges: screen + loading bay | obstacle zone + gate + ramp | deposit + finish
GROUPS = [range(0, 4), range(4, 8), range(8, 12)]


def get_map_and_pose(timeout=20.0):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('pick_test_points')
    got = []
    node.create_subscription(OccupancyGrid, '/map', got.append, QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    buf = Buffer()
    TransformListener(buf, node)
    pose = None
    end = node.get_clock().now().nanoseconds / 1e9 + timeout
    while node.get_clock().now().nanoseconds / 1e9 < end:
        rclpy.spin_once(node, timeout_sec=0.3)
        try:
            t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            pose = (t.transform.translation.x, t.transform.translation.y)
        except Exception:
            pass
        if got and pose:
            break
    rclpy.try_shutdown()
    if not got:
        sys.exit('no /map received - is slam_toolbox running (run_live_test.sh)?')
    if not pose:
        sys.exit('no map -> base_footprint pose - is SLAM localised?')
    return got[-1], pose


def load_map_file(path):
    """A map_saver .yaml + .pgm as an OccupancyGrid-like object (data: -1 / 0 / 100)."""
    import types
    import yaml
    meta = yaml.safe_load(open(path))
    img_path = os.path.join(os.path.dirname(os.path.abspath(path)), meta['image'])
    with open(img_path, 'rb') as f:
        assert f.readline().strip() == b'P5', 'expected a binary PGM'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        maxval = int(f.readline())
        px = np.frombuffer(f.read(w * h), np.uint8).reshape(h, w).astype(float)
    occ = (maxval - px) / maxval if not meta.get('negate', 0) else px / maxval
    data = np.full((h, w), -1, np.int16)
    data[occ > meta['occupied_thresh']] = 100
    data[occ < meta['free_thresh']] = 0
    data = data[::-1]                                         # PGM top row = highest y
    origin = types.SimpleNamespace(x=meta['origin'][0], y=meta['origin'][1])
    return types.SimpleNamespace(
        info=types.SimpleNamespace(resolution=meta['resolution'], width=w, height=h,
                                   origin=types.SimpleNamespace(position=origin)),
        data=data.flatten().tolist())


def floor(m, start):
    """Candidate cells reachable from the robot (or, if the robot is boxed in or not
    given, from the largest open area): arrays x, y, clearance (m) and the start used."""
    res = m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    free = (grid >= 0) & (grid <= 50)                       # unknown counts as blocked
    clear = ndimage.distance_transform_edt(free) * res
    passable = clear >= PASS_CLEAR
    labels, n = ndimage.label(passable)
    if not n:
        sys.exit('no passable floor in the map - map more of the area')
    sizes = ndimage.sum(passable, labels, range(1, n + 1))
    largest = 1 + int(np.argmax(sizes))
    region = None
    if start is not None:
        r0, c0 = int((start[1] - oy) / res), int((start[0] - ox) / res)
        if 0 <= r0 < grid.shape[0] and 0 <= c0 < grid.shape[1]:
            if not passable[r0, c0]:                          # robot hugging a wall
                rr, cc = np.nonzero(passable)
                k = np.argmin((rr - r0) ** 2 + (cc - c0) ** 2)
                r0, c0 = rr[k], cc[k]
            region = labels[r0, c0]
        if region is None or sizes[region - 1] * res * res < 1.0:
            print('robot at (%.2f, %.2f) is boxed in (%.1f m2 reachable) - using the largest open area;'
                  ' drive it there before the run' % (start[0], start[1],
                                                       0 if region is None else sizes[region - 1] * res * res))
            region = None
    if region is None:
        region = largest
        cl = np.where(labels == region, clear, 0)
        r0, c0 = np.unravel_index(np.argmax(cl), cl.shape)    # most open spot = start
        start = (ox + (c0 + 0.5) * res, oy + (r0 + 0.5) * res)
    reach = labels == region
    rr, cc = np.nonzero(reach)
    print('map %.1f x %.1f m, start (%.2f, %.2f), reachable floor %.1f m2, most open spot %.2f m'
          % (grid.shape[1] * res, grid.shape[0] * res, start[0], start[1],
             len(rr) * res * res, clear[reach].max()))

    # rooms: the reachable floor's open parts, split where it narrows (doorways).
    # R = room number per candidate cell (largest room = 1, 0 = doorway / corridor).
    open_lab, n_open = ndimage.label(reach & (clear >= ROOM_CLEAR))
    sizes = ndimage.sum(np.ones_like(open_lab), open_lab, range(1, n_open + 1)) * res * res
    big = [i + 1 for i in np.argsort(-sizes) if sizes[i] >= ROOM_MIN_M2]
    renum = np.zeros(n_open + 1, int)
    for k, lab in enumerate(big):
        renum[lab] = k + 1
        r_, c_ = np.nonzero(open_lab == lab)
        print('room %d: %.1f m2 around (%.1f, %.1f)'
              % (k + 1, sizes[lab - 1], ox + (c_.mean() + 0.5) * res, oy + (r_.mean() + 0.5) * res))
    R = renum[open_lab[rr, cc]]
    return ox + (cc + 0.5) * res, oy + (rr + 0.5) * res, clear[rr, cc], R, start


def room_plan(n_rooms):
    """Room number allowed for each GROUP (None = anywhere): screen + loading in the
    largest room, deposit + finish in the second, the obstacle / gate legs in a third
    if there is one, otherwise anywhere (they then cross between the rooms)."""
    if n_rooms < 2:
        return [None, None, None]
    return [1, 3 if n_rooms >= 3 else None, 2]


def layout(X, Y, C, R, start, min_clear, spacing, rooms=True, tries=400, top_k=6, seed=1):
    """Randomised greedy placement of all SLOTS; returns (points dict, worst clearance) or None.
    rooms=True spreads the slot GROUPS over the rooms in R (see room_plan)."""
    ok = C >= min_clear
    X, Y, C, R = X[ok], Y[ok], C[ok], R[ok]
    if len(X) < len(SLOTS):
        return None
    plan = room_plan(len(set(R[R > 0].tolist())) if rooms else 0)
    room_of_slot = [plan[g] for g, rng_ in enumerate(GROUPS) for _ in rng_]
    first_of_group = {rng_[0] for rng_ in GROUPS}
    rng = np.random.default_rng(seed)
    best = None
    for t in range(tries):
        pts = {'start': (start[0], start[1], None)}
        used = np.zeros(len(X), bool)
        for i, (name, anchor, dmin, dmax) in enumerate(SLOTS):
            if anchor.endswith('.*'):
                group = [v for k, v in pts.items() if k.startswith(anchor[:-1])]
                ax, ay = np.mean([g[0] for g in group]), np.mean([g[1] for g in group])
            else:
                ax, ay = pts[anchor][0], pts[anchor][1]
            d = np.hypot(X - ax, Y - ay)
            room = room_of_slot[i]
            if room is not None and i in first_of_group:
                dmax = np.inf                      # first point in a new room: any distance
            mask = (d >= dmin) & (d <= dmax) & ~used
            if room is not None:
                mask &= R == room
            for k, (px, py, _) in pts.items():
                if k != 'start':
                    mask &= np.hypot(X - px, Y - py) >= spacing
            idx = np.nonzero(mask)[0]
            if not len(idx):
                break
            order = idx[np.argsort(-(C[idx] + 0.05 * d[idx]))]   # most open, then a longer leg
            pick = order[0] if t == 0 else order[rng.integers(min(top_k, len(order)))]
            pts[name] = (X[pick], Y[pick], C[pick])
            used |= np.hypot(X - X[pick], Y - Y[pick]) < spacing
        if len(pts) - 1 != len(SLOTS):
            continue
        worst = min(v[2] for k, v in pts.items() if k != 'start')
        total = sum(v[2] for k, v in pts.items() if k != 'start')
        if best is None or (worst, total) > (best[1], best[2]):
            best = (pts, worst, total)
    return None if best is None else best[:2]


def headings(p):
    yaw = lambda a, b: math.atan2(p[b][1] - p[a][1], p[b][0] - p[a][0])  # noqa: E731
    return {
        'classify': yaw('start', 'classify'),
        'loading.metal': yaw('classify', 'loading.metal'),
        'loading.plastic': yaw('classify', 'loading.plastic'),
        'loading.organic': yaw('classify', 'loading.organic'),
        'obstacle_zone_exit': yaw('loading.plastic', 'obstacle_zone_exit'),
        'gate_approach': yaw('gate_approach', 'gate_through'),     # faces the gate
        'gate_through': yaw('gate_approach', 'gate_through'),
        'ramp': yaw('gate_approach', 'ramp'),
        'offload.plastic': yaw('gate_through', 'offload.plastic'),
        'offload.organic': yaw('gate_through', 'offload.organic'),
        'offload.metal': yaw('gate_through', 'offload.metal'),
        'finish': yaw('offload.organic', 'finish'),
    }


def yaml_text(p, start):
    h = headings(p)
    f = lambda k: '[%.2f, %.2f, %.2f]' % (p[k][0], p[k][1], h[k])  # noqa: E731
    gate_len = math.hypot(p['gate_through'][0] - p['gate_approach'][0],
                          p['gate_through'][1] - p['gate_approach'][1])
    gate_range = max(0.35, min(0.8, 0.6 * gate_len))
    return """# Test run on the live SLAM map - every checkpoint placed automatically by
# test/pick_test_points.py (start (%.2f, %.2f) - begin the run there; tightest point %.2f m
# from a wall). Map frame = this SLAM session: re-pick after restarting SLAM.
# Route: classify -> loading zone for the waste -> obstacle zone exit -> gate
# approach: clear %.2f m ahead -> gate through, blocked (stand in front) -> ramp
# point -> offload section for the waste (colour check warns: no real bins) ->
# turn 180, hopper -> finish zone -> controlled stop.
mission_tree:
  ros__parameters:
    wait_for_start: true
    runs: 1

    classify_pose: %s       # the "screen"
    classify_stable_count: 3

    loading:
      metal:   %s
      plastic: %s
      organic: %s
    dock_distance: 0.0                     # 0 = no drive-in nudge
    load_wait: 2.0

    obstacle_zone_exit: %s
    esp32_stop_cm: 15.0
    ultrasonic_stop_distance: 0.15
    obstacle_retries: 5
    obstacle_pause: 2.0

    gate_approach: %s     # faces gate_through
    gate_through:  %s
    gate_wait: 3.5
    gate_source: lidar
    gate_open_range: %.2f
    ramp_route: %s

    offload:
      plastic: %s     # BLUE
      organic: %s     # GREEN
      metal:   %s     # RED
    offload_turn: 3.14159
    hopper_open_angle: 90.0
    hopper_closed_angle: 162.0
    hopper_open_time: 2.0

    finish: %s
""" % (start[0], start[1], min(v[2] for k, v in p.items() if k != 'start'), gate_range,
       f('classify'), f('loading.metal'), f('loading.plastic'), f('loading.organic'),
       f('obstacle_zone_exit'), f('gate_approach'), f('gate_through'), gate_range, f('ramp'),
       f('offload.plastic'), f('offload.organic'), f('offload.metal'), f('finish'))


COLOURS = {'classify': (230, 140, 0), 'loading': (160, 90, 30), 'obstacle_zone_exit': (120, 120, 120),
           'gate_approach': (230, 200, 0), 'gate_through': (230, 200, 0), 'ramp': (200, 0, 200),
           'offload.plastic': (40, 80, 230), 'offload.organic': (40, 170, 40),
           'offload.metal': (220, 20, 20), 'finish': (0, 0, 0), 'start': (0, 200, 200)}


def write_png(path, m, p):
    res = m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)[::-1]
    img = np.full(g.shape + (3,), 205, np.uint8)
    img[(g >= 0) & (g <= 50)] = 255
    img[g > 50] = 0
    S = 6
    img = img.repeat(S, 0).repeat(S, 1)
    H = g.shape[0]
    for k, (x, y, _) in p.items():
        col = COLOURS.get(k, COLOURS.get(k.split('.')[0], (0, 0, 0)))
        px, py = int((x - ox) / res * S), int((H - (y - oy) / res) * S)
        rad = 9 if k in ('start', 'finish') else 7
        yy, xx = np.ogrid[:img.shape[0], :img.shape[1]]
        img[(yy - py) ** 2 + (xx - px) ** 2 <= rad * rad] = col
    raw = b''.join(b'\x00' + row.tobytes() for row in img)
    chunk = lambda t, d: struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)  # noqa: E731
    with open(path, 'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', img.shape[1], img.shape[0], 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def solve(X, Y, C, R, start, want_clear, spacing, rooms=True):
    """Spread over the rooms if that fits, else everything wherever it fits."""
    n_rooms = len(set(R[R > 0].tolist()))
    for spread in ((True, False) if rooms and n_rooms >= 2 else (False,)):
        for mc in (want_clear, 0.4, 0.35, 0.3):
            for sp in (spacing, 0.5):
                res = layout(X, Y, C, R, start, mc, sp, rooms=spread)
                if res:
                    if (mc, sp) != (want_clear, spacing):
                        print('note: relaxed to %.2f m clearance / %.2f m spacing to fit everything'
                              % (mc, sp))
                    if spread:
                        print('spread over %d rooms: screen + loading in room 1, deposit + finish in '
                              'room 2, obstacle / gate legs %s'
                              % (n_rooms, 'in room 3' if n_rooms >= 3 else 'between them'))
                    elif rooms and n_rooms >= 2:
                        print('note: could not spread over the rooms - all in one area')
                    return res
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--min-clear', type=float, default=0.5, help='wanted clearance at every point (m)')
    ap.add_argument('--spacing', type=float, default=0.6, help='minimum distance between points (m)')
    ap.add_argument('--map', help='saved map .yaml instead of the live /map (same SLAM session = same frame)')
    ap.add_argument('--one-area', action='store_true',
                    help='do not spread the checkpoints over the rooms')
    ap.add_argument('--start', nargs=2, type=float, metavar=('X', 'Y'),
                    help='start position (default: the robot, or the most open spot with --map)')
    a = ap.parse_args()
    if a.map:
        m, start = load_map_file(a.map), (tuple(a.start) if a.start else None)
    else:
        m, start = get_map_and_pose()
        if a.start:
            start = tuple(a.start)
    X, Y, C, R, start = floor(m, start)
    res = solve(X, Y, C, R, start, a.min_clear, a.spacing, rooms=not a.one_area)
    if not res:
        sys.exit('could not fit all %d checkpoints (>= 0.3 m from walls, >= 0.5 m apart) - '
                 'map more open floor' % len(SLOTS))
    p, worst = res
    for name, _, _, _ in SLOTS:
        x, y, c = p[name]
        print('%-20s (%5.2f, %5.2f)  clearance %.2f m' % (name, x, y, c))
    print('tightest point: %.2f m from a wall' % worst)
    text = yaml_text(p, start)
    if a.dry_run:
        print(text)
        return
    with open(CONFIG, 'w') as f:
        f.write(text)
    png = os.path.expanduser('~/map_points.png')
    write_png(png, m, p)
    print('wrote %s and %s' % (CONFIG, png))
    print('picture: cyan start, orange classify, brown loading, grey obstacle exit, yellow gate '
          'approach/through, magenta ramp, blue/green/red offload sections, black finish')


if __name__ == '__main__':
    main()
