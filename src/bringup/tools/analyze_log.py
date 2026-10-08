#!/usr/bin/env python3
"""
Error of each pose estimate vs Gazebo ground truth, from a gt_logger.py CSV.

  python3 analyze_log.py /tmp/run.csv --spawn 0.3 0.3 [--table] [--peaks 0.12]

The "map" column is AMCL when localizing, slam_toolbox when mapping.
"""

import argparse

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--spawn', nargs=2, type=float, default=[0.3, 0.3])
    ap.add_argument('--table', action='store_true', help='print a ~30-row time table')
    ap.add_argument('--peaks', type=float, help='list samples with map error above this (m)')
    ap.add_argument('--map-label', default='MAP')
    a = ap.parse_args()
    d = np.genfromtxt(a.csv, delimiter=',', names=True)
    sx, sy = a.spawn
    t = d['t'] - d['t'][0]

    def err(x, y, yw):
        pos = np.hypot(x + sx - d['gx'], y + sy - d['gy'])
        ang = np.degrees(np.abs(np.arctan2(np.sin(yw - d['gyaw']), np.cos(yw - d['gyaw']))))
        return pos, ang

    est = {a.map_label: err(d['ax'], d['ay'], d['ayaw']),
           'EKF': err(d['ex'], d['ey'], d['eyaw']),
           'WHEEL': err(d['wx'], d['wy'], d['wyaw'])}

    if a.table:
        step = max(1, len(d) // 30)
        print('    t  true(x,y)      pitch | ' + ' | '.join(f'{k:>5} pos / yaw' for k in est))
        for i in range(0, len(d), step):
            cols = ' | '.join(f'{p[i]:5.2f} m {y[i]:5.1f}°' for p, y in est.values())
            print(f'{t[i]:5.1f} ({d["gx"][i]:5.2f},{d["gy"][i]:5.2f}) {d["gpitch"][i]:5.1f} | {cols}')
    for k, (p, y) in est.items():
        print(f'{k:6} pos err mean {p.mean():.3f}  95% {np.percentile(p, 95):.3f}  max {p.max():.3f} m'
              f' | yaw err mean {y.mean():.1f}  max {y.max():.1f} deg | final {p[-1]:.3f} m {y[-1]:.1f} deg')
    if a.peaks:
        p = est[a.map_label][0]
        for i in np.where(p > a.peaks)[0]:
            print(f'  t {t[i]:.1f} true ({d["gx"][i]:.2f},{d["gy"][i]:.2f}) pitch {d["gpitch"][i]:.1f}'
                  f'  err {p[i]:.2f}')
        print(f'samples over {a.peaks} m: {(p > a.peaks).sum()} of {len(p)}')


if __name__ == '__main__':
    main()
