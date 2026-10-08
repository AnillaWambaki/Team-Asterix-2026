#!/usr/bin/env python3
"""
Clears the dynamic gate out of a saved map (.pgm), in place.

The gate's state changes between runs, so it must not be part of the static
map - otherwise the planner treats Path 2 as permanently blocked. Nav2's
costmap obstacle layer marks it live from the lidar instead (and clears it
again once it has seen the gate open).

A closed gate seen during the mapping phase is written into the map as a
wall; this marks the gate's corridor cross-section as free space.

  # sim map (map frame = spawn at world 0.3, 0.3):
  python3 erase_gate_from_map.py ../../navigation/maps/gamefield_sim --spawn 0.3 0.3
  # any map, gate given directly in that map's frame:
  python3 erase_gate_from_map.py <map> --box XMIN XMAX YMIN YMAX

For the real robot: find the gate's corners in RViz ("Publish Point" on the
map) once, then use --box. Keep the box between the corridor walls so they
stay in the map.
"""

import argparse

import numpy as np
import yaml

import gamefield as gf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map', help='map path without extension (or the .yaml)')
    ap.add_argument('--spawn', nargs=2, type=float,
                    help='sim: world x y the map was started from (yaw 0)')
    ap.add_argument('--box', nargs=4, type=float, metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                    help='gate region in the map frame')
    ap.add_argument('--margin', type=float, default=0.08,
                    help='extra clearance along the corridor (m)')
    a = ap.parse_args()
    if bool(a.spawn) == bool(a.box):
        ap.error('give exactly one of --spawn or --box')
    base = a.map[:-5] if a.map.endswith('.yaml') else a.map
    meta = yaml.safe_load(open(base + '.yaml'))

    if a.box:
        x0, x1, y0, y1 = a.box
    else:
        # gate cross-section between the corridor walls, in the map frame
        x0, x1 = (v - a.spawn[0] for v in gf.GATE_BOX['x'])
        y0, y1 = (v - a.spawn[1] for v in gf.GATE_BOX['y'])
        # shrink across the corridor so the walls survive, widen along it
        x0, x1 = x0 + 0.03, x1 - 0.03
    y0, y1 = y0 - a.margin, y1 + a.margin

    with open(base + '.pgm', 'rb') as f:
        header = [f.readline()]
        while header[-1].startswith(b'#') or len(header) == 1:
            header.append(f.readline())
        w, h = map(int, header[-1].split())
        header.append(f.readline())
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w).copy()

    res = meta['resolution']
    ox, oy = meta['origin'][:2]
    j0, j1 = int(np.floor((x0 - ox) / res)), int(np.ceil((x1 - ox) / res))
    i0, i1 = int(np.floor((y0 - oy) / res)), int(np.ceil((y1 - oy) / res))
    j0, j1 = max(j0, 0), min(j1, w)
    i0, i1 = max(i0, 0), min(i1, h)
    rows = slice(h - i1, h - i0)  # pgm is stored top-down
    region = img[rows, j0:j1]
    n_occ = int((region == 0).sum())
    region[:] = 254
    with open(base + '.pgm', 'wb') as f:
        f.writelines(header)
        f.write(img.tobytes())
    print(f'cleared x {x0:.2f}..{x1:.2f}, y {y0:.2f}..{y1:.2f} (map frame): '
          f'{region.size} cells, {n_occ} were occupied')


if __name__ == '__main__':
    main()
