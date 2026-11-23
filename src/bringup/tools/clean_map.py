#!/usr/bin/env python3
"""Clean a saved Nav2 occupancy map (.pgm + .yaml).

SLAM maps come out of a run with three kinds of junk that cost you on the
course: isolated speckle the planner treats as obstacles, free space bled
through the walls into the void outside the arena, and hairline gaps in walls
that make the planner try to squeeze through something solid.

  python3 clean_map.py maps/gamefield_nov23 -o maps/gamefield_clean
  python3 clean_map.py maps/gamefield_nov23 -o maps/gamefield_clean --crop

Writes <out>.pgm and <out>.yaml (origin corrected if --crop is used) and leaves
the input untouched. --preview writes a PNG showing what changed.

Pixel values follow the map_server convention: 0 occupied, 254 free,
205 unknown.
"""

import argparse
import os
import shutil

import cv2
import numpy as np
import yaml

OCC, FREE, UNK = 0, 254, 205


def load(stem):
    yaml_path = stem + '.yaml'
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img_name = meta['image']
    img_path = img_name if os.path.isabs(img_name) else os.path.join(
        os.path.dirname(os.path.abspath(yaml_path)), img_name)
    img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit('could not read image: %s' % img_path)
    return img, meta, yaml_path


def classify(img, meta):
    """occupied / free / unknown masks, honouring the yaml thresholds."""
    negate = int(meta.get('negate', 0))
    p = img.astype(np.float32) / 255.0
    occ_p = p if negate else (1.0 - p)                 # probability of occupancy
    occupied = occ_p > float(meta.get('occupied_thresh', 0.65))
    free = occ_p < float(meta.get('free_thresh', 0.196))
    unknown = ~(occupied | free)
    return occupied, free, unknown


def despeckle(mask, min_px, connectivity=8):
    """Drop connected components smaller than min_px. Returns (mask, removed)."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(
        mask.astype(np.uint8), connectivity)
    out = np.zeros_like(mask)
    removed = 0
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= min_px:
            out |= labels == i
        else:
            removed += 1
    return out, removed


def largest_free_region(free, seed_rc=None):
    """Keep only the free region the robot can actually reach."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(free.astype(np.uint8), 4)
    if n <= 1:
        return free, 0
    if seed_rc is not None:
        keep = labels[seed_rc]
        if keep == 0:                                   # seed not on free space
            seed_rc = None
    if seed_rc is None:
        keep = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    kept = labels == keep
    return kept, int((free & ~kept).sum())


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('stem', help='input map path without extension')
    ap.add_argument('-o', '--out', required=True, help='output path without extension')
    ap.add_argument('--min-obstacle', type=int, default=4,
                    help='drop occupied blobs smaller than this many pixels (default 4)')
    ap.add_argument('--min-free', type=int, default=12,
                    help='drop free islands smaller than this many pixels (default 12)')
    ap.add_argument('--close', type=int, default=0,
                    help='close wall gaps with an NxN kernel (try 3; 0 = off)')
    ap.add_argument('--keep-all-free', action='store_true',
                    help='do not seal free space outside the arena')
    ap.add_argument('--seed', nargs=2, type=float, metavar=('X', 'Y'),
                    help='a point in metres known to be inside the arena '
                         '(default: the largest free region)')
    ap.add_argument('--crop', action='store_true',
                    help='trim empty border and correct the yaml origin')
    ap.add_argument('--margin', type=int, default=10, help='cells to keep when cropping')
    ap.add_argument('--preview', metavar='PNG', help='write a before/after image')
    args = ap.parse_args()

    img, meta, _ = load(args.stem)
    occupied, free, _ = classify(img, meta)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    h, w = img.shape
    before = (int(occupied.sum()), int(free.sum()))

    occupied, dropped_obs = despeckle(occupied, args.min_obstacle)

    if args.close > 0:
        k = np.ones((args.close, args.close), np.uint8)
        occupied = cv2.morphologyEx(occupied.astype(np.uint8), cv2.MORPH_CLOSE, k).astype(bool)

    free &= ~occupied
    free, dropped_free = despeckle(free, args.min_free)

    sealed = 0
    if not args.keep_all_free:
        seed_rc = None
        if args.seed:
            col = int(round((args.seed[0] - ox) / res))
            row = h - 1 - int(round((args.seed[1] - oy) / res))
            if 0 <= row < h and 0 <= col < w:
                seed_rc = (row, col)
            else:
                print('warning: seed is outside the map, using largest region')
        free, sealed = largest_free_region(free, seed_rc)

    out = np.full((h, w), UNK, np.uint8)
    out[free] = FREE
    out[occupied] = OCC

    if args.crop:
        ys, xs = np.where(out != UNK)
        if len(ys):
            m = args.margin
            r0, r1 = max(0, ys.min() - m), min(h, ys.max() + m + 1)
            c0, c1 = max(0, xs.min() - m), min(w, xs.max() + m + 1)
            out = out[r0:r1, c0:c1]
            # origin is the bottom-left corner in metres: x shifts by the left
            # crop, y by how many rows were removed from the BOTTOM of the image
            ox += c0 * res
            oy += (h - r1) * res
            h, w = out.shape

    out_pgm = args.out + '.pgm'
    os.makedirs(os.path.dirname(os.path.abspath(out_pgm)), exist_ok=True)
    cv2.imwrite(out_pgm, out)

    new_meta = dict(meta)
    new_meta['image'] = os.path.basename(out_pgm)
    new_meta['origin'] = [round(float(ox), 6), round(float(oy), 6), float(meta['origin'][2])]
    with open(args.out + '.yaml', 'w') as f:
        yaml.safe_dump(new_meta, f, default_flow_style=None, sort_keys=False)

    # carry the slam_toolbox pose graph across if it is there
    for ext in ('.posegraph', '.data'):
        src = args.stem + ext
        if os.path.exists(src) and os.path.abspath(src) != os.path.abspath(args.out + ext):
            shutil.copy2(src, args.out + ext)

    after = (int(occupied.sum()), int(free.sum()))
    print('%dx%d @ %.3f m/cell -> %dx%d' % (img.shape[1], img.shape[0], res, w, h))
    print('occupied %d -> %d cells (%d speckle blobs dropped)' % (before[0], after[0], dropped_obs))
    print('free     %d -> %d cells (%d islands dropped, %d cells sealed outside)'
          % (before[1], after[1], dropped_free, sealed))
    print('origin   [%.3f, %.3f]' % (ox, oy))
    print('wrote    %s + .yaml' % out_pgm)

    if args.preview:
        a = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        b = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)
        if a.shape != b.shape:
            a = cv2.resize(a, (b.shape[1], b.shape[0]), interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(args.preview, np.hstack([a, np.full((b.shape[0], 4, 3), 90, np.uint8), b]))
        print('preview  %s' % args.preview)


if __name__ == '__main__':
    main()
