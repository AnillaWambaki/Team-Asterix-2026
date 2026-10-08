#!/usr/bin/env python3
"""
Score a saved map (.pgm/.yaml from mapping_run.py) against the gamefield's
true walls.

The map frame is the robot's spawn pose, so pass the spawn used while
mapping (yaw 0 assumed).

  python3 eval_map.py ../../navigation/maps/gamefield_sim --spawn 0.3 0.3 [--png /tmp/eval.png]

Prints the share of occupied map cells within 5 / 10 cm of a real wall and
the mean error. Good maps from the automated sim run scored ~99 % within
10 cm, mean 2.5-3 cm.
"""

import argparse

import numpy as np
import yaml
from scipy import ndimage

import gamefield as gf


def read_pgm(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(), np.uint8).reshape(h, w)[::-1]  # bottom-up


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map', help='path without extension (or the .yaml)')
    ap.add_argument('--spawn', nargs=2, type=float, default=[0.3, 0.3])
    ap.add_argument('--png')
    a = ap.parse_args()
    base = a.map[:-5] if a.map.endswith('.yaml') else a.map
    meta = yaml.safe_load(open(base + '.yaml'))
    img = read_pgm(base + '.pgm')
    res = meta['resolution']
    ox, oy, _ = meta['origin']
    sx, sy = a.spawn

    occ, free = img == 0, img == 254
    print(f'map {img.shape[1]}x{img.shape[0]} @ {res:.3f} m: {occ.sum()} occupied cells, '
          f'{free.sum() * res * res:.2f} m2 free, {(img == 205).sum() * res * res:.2f} m2 unknown')

    truth = gf.rasterize(gf.load_field_world())
    dt = ndimage.distance_transform_edt(~truth) * gf.GRID['res']
    ys, xs = np.where(occ)
    wx = ox + (xs + 0.5) * res + sx
    wy = oy + (ys + 0.5) * res + sy
    ti = np.clip(((wy - gf.GRID['y0']) / gf.GRID['res']).astype(int), 0, truth.shape[0] - 1)
    tj = np.clip(((wx - gf.GRID['x0']) / gf.GRID['res']).astype(int), 0, truth.shape[1] - 1)
    d = dt[ti, tj]
    print(f'occupied cells within 5 cm of a real wall: {100 * (d <= 0.05).mean():.1f}%  '
          f'(within 10 cm: {100 * (d <= 0.10).mean():.1f}%)  worst {d.max():.2f} m')
    print(f'mean wall error {d.mean():.3f} m')

    if a.png:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        g = gf.GRID
        T = np.ones(truth.shape + (3,))
        T[truth] = [0.7, 0.7, 0.7]
        fig, ax = plt.subplots(figsize=(8, 15))
        ax.imshow(T, origin='lower', extent=[g['x0'], g['x0'] + g['nx'] * g['res'],
                                             g['y0'], g['y0'] + g['ny'] * g['res']])
        ax.scatter(wx, wy, s=3, c=np.where(d <= 0.05, 'b', 'r'), marker='s', linewidths=0)
        ax.set_title('grey = true walls, blue = mapped wall OK, red = >5 cm off')
        ax.set_aspect('equal')
        fig.savefig(a.png, dpi=55)
        print('plot ->', a.png)


if __name__ == '__main__':
    main()
