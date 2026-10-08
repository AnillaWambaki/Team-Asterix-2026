#!/usr/bin/env python3
"""
Plan a mapping/test route through the gamefield and write it as a
mapping_run.py route file (waypoints in the SLAM map frame = relative to the
robot's spawn).

A* on the gamefield mesh, walls inflated by the robot's footprint radius,
cost biased towards corridor centres; ramp sides (3-5 cm drops) count as
walls, ramp tops are drivable.

  python3 plan_route.py --spawn 0.3 0.3 --out ../../navigation/config/mapping_route_sim.yaml \
      --goals "-0.5,0.95 -0.55,1.45 -1.15,0.9 ..." [--png /tmp/route.png]
"""

import argparse
import heapq

import numpy as np
from scipy import ndimage

import gamefield as gf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--spawn', nargs=2, type=float, default=[0.3, 0.3], help='world x y (yaw 0)')
    ap.add_argument('--goals', required=True, help='"x,y x,y ..." world coords, visited in order')
    ap.add_argument('--radius', type=float, default=0.20, help='robot clearance radius (m)')
    ap.add_argument('--gate', choices=['closed', 'open'], default='closed',
                    help='treat the dynamic gate as a wall or not')
    ap.add_argument('--step', type=float, default=0.15, help='waypoint spacing (m)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--png', help='optional plot of the route')
    a = ap.parse_args()

    res = 0.02  # plan on a 2 cm grid (tools raster is 1 cm)
    w = gf.load_field_world()
    walls = gf.rasterize(w, include_gate=(a.gate == 'closed'))[::2, ::2]
    ramp_sides = gf.rasterize(w, ramp_edges=True)[::2, ::2]
    blocked = walls | ramp_sides
    ny, nx = blocked.shape
    k = int(round(a.radius / res))
    yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
    free = ~ndimage.binary_dilation(blocked, structure=(xx * xx + yy * yy <= k * k))
    dist = ndimage.distance_transform_edt(~blocked) * res
    cost = 1 + 3 * np.clip(0.35 - dist, 0, None) / 0.35

    x0, y0 = gf.GRID['x0'], gf.GRID['y0']
    cell = lambda p: (int(round((p[1] - y0) / res)), int(round((p[0] - x0) / res)))  # noqa: E731
    world = lambda c: (x0 + c[1] * res, y0 + c[0] * res)  # noqa: E731

    def astar(pa, pb):
        s, g = cell(pa), cell(pb)
        for name, c in (('start', s), ('goal', g)):
            if not free[c]:
                raise SystemExit(f'{name} {world(c)} is inside a wall/clearance zone')
        best = {s: 0.0}
        came = {}
        pq = [(0.0, s)]
        while pq:
            _, c = heapq.heappop(pq)
            if c == g:
                break
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nb = (c[0] + di, c[1] + dj)
                if not (0 <= nb[0] < ny and 0 <= nb[1] < nx) or not free[nb]:
                    continue
                ng = best[c] + np.hypot(di, dj) * cost[nb]
                if ng < best.get(nb, 1e18):
                    best[nb] = ng
                    came[nb] = c
                    heapq.heappush(pq, (ng + np.hypot(nb[0] - g[0], nb[1] - g[1]), nb))
        if g not in came and g != s:
            raise SystemExit(f'no path {pa} -> {pb}')
        path = [g]
        while path[-1] != s:
            path.append(came[path[-1]])
        return [world(c) for c in path[::-1]]

    goals = [tuple(map(float, g.split(','))) for g in a.goals.split()]
    full = [tuple(a.spawn)]
    for g in goals:
        full += astar(full[-1], g)[1:]
    full = np.array(full)
    keep, acc = [full[0]], 0.0
    for i in range(1, len(full)):
        acc += np.linalg.norm(full[i] - full[i - 1])
        if acc >= a.step:
            keep.append(full[i])
            acc = 0.0
    keep.append(full[-1])
    keep = np.array(keep)
    length = np.sum(np.linalg.norm(np.diff(full, axis=0), axis=1))

    rel = keep - np.array(a.spawn)
    lines = ['# Route for mapping_run.py (autodrive:=true), written by tools/plan_route.py.',
             '# Waypoints are in the SLAM "map" frame, i.e. relative to where the robot',
             f'# starts: world ({a.spawn[0]}, {a.spawn[1]}), yaw 0. A*, {a.radius:.2f} m clearance,',
             f'# corridor-centred, gate {a.gate}. {length:.1f} m.',
             '#   ros2 launch bringup launch_sim.launch.py '
             f'spawn_x:={a.spawn[0]} spawn_y:={a.spawn[1]} spawn_yaw:=0.0',
             '# goals (world): ' + a.goals,
             'waypoints:']
    lines += [f'  - [{x:.2f}, {y:.2f}]' for x, y in rel]
    with open(a.out, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'{len(keep)} waypoints, {length:.1f} m -> {a.out}')

    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        img = np.ones((ny, nx, 3))
        img[free] = [0.8, 1, 0.8]
        img[blocked] = 0
        fig, ax = plt.subplots(figsize=(8, 15))
        ax.imshow(img, origin='lower', extent=[x0, x0 + nx * res, y0, y0 + ny * res])
        ax.plot(keep[:, 0], keep[:, 1], 'b.-', lw=1)
        for i, g in enumerate(goals):
            ax.annotate(str(i), g, color='r', fontsize=14)
        ax.plot(*a.spawn, 'r*', ms=15)
        ax.grid(True, lw=0.3)
        fig.savefig(a.png, dpi=55)
        print('plot ->', a.png)


if __name__ == '__main__':
    main()
