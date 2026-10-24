#!/usr/bin/env python3
"""Accuracy of the YOLO26n waste detector on the AI HAT vs the CPU, against labelled images.

For a YOLO-format folder (images/ + labels/ with "class cx cy w h", normalised), runs the
compiled .hef on the Hailo-8L and the float end-to-end ONNX on the CPU, matches detections
to the ground-truth boxes (same class, IoU >= 0.5) and prints precision and recall for both.

  python eval_yolo26_hailo.py --hef rdj_yolo26n_hailo8l.hef --onnx rdj_yolo26n.onnx --data test/
"""

import argparse
import glob
import os
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import yolo26_decode as yd  # noqa: E402

NAMES = ['metal', 'organic', 'plastic']


def iou(a, b):
    x1, y1, x2, y2 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def load_labels(path, w, h):
    boxes = []
    if os.path.exists(path):
        for line in open(path):
            p = line.split()
            if len(p) >= 5:
                c, cx, cy, bw, bh = int(p[0]), *map(float, p[1:5])
                boxes.append([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h, c])
    return boxes


def score(dets, gts, stats):
    used = set()
    for d in sorted(dets, key=lambda d: -d[4]):
        best, j = 0.0, None
        for k, g in enumerate(gts):
            if k not in used and int(g[4]) == int(d[5]):
                v = iou(d, g)
                if v > best:
                    best, j = v, k
        if best >= 0.5:
            used.add(j); stats['tp'] += 1; stats['per_class_tp'][int(d[5])] += 1
        else:
            stats['fp'] += 1
    stats['fn'] += len(gts) - len(used)


def report(name, s, ms):
    p = s['tp'] / max(1, s['tp'] + s['fp']); r = s['tp'] / max(1, s['tp'] + s['fn'])
    print('%-7s precision %.2f  recall %.2f  (correct %d, wrong %d, missed %d)  %.0f ms/frame'
          % (name, p, r, s['tp'], s['fp'], s['fn'], ms))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hef', required=True)
    ap.add_argument('--onnx', required=True)
    ap.add_argument('--data', required=True, help='folder with images/ and labels/')
    ap.add_argument('--conf', type=float, default=0.25)
    a = ap.parse_args()

    import onnxruntime as ort
    from hailo_platform import (HEF, VDevice, HailoStreamInterface, ConfigureParams,
                                InputVStreamParams, OutputVStreamParams, InferVStreams, FormatType)
    sess = ort.InferenceSession(a.onnx, providers=['CPUExecutionProvider'])
    hef = HEF(a.hef)
    new = lambda: {'tp': 0, 'fp': 0, 'fn': 0, 'per_class_tp': [0] * len(NAMES)}
    cpu_s, hat_s = new(), new()
    cpu_t = hat_t = 0.0
    gt_per_class = [0] * len(NAMES)
    images = sorted(glob.glob(os.path.join(a.data, 'images', '*')))
    with VDevice() as vd:
        ng = vd.configure(hef, ConfigureParams.create_from_hef(hef=hef, interface=HailoStreamInterface.PCIe))[0]
        ip = InputVStreamParams.make(ng, format_type=FormatType.UINT8)
        op = OutputVStreamParams.make(ng, format_type=FormatType.FLOAT32)
        name = hef.get_input_vstream_infos()[0].name
        with InferVStreams(ng, ip, op) as pipe, ng.activate(ng.create_params()):
            for f in images:
                rgb = np.asarray(Image.open(f).convert('RGB'))
                h, w = rgb.shape[:2]
                lb, s, pad = yd.letterbox(rgb)
                stem = os.path.splitext(os.path.basename(f))[0]
                gts = load_labels(os.path.join(a.data, 'labels', stem + '.txt'), w, h)
                for g in gts:
                    gt_per_class[int(g[4])] += 1

                t0 = time.perf_counter()
                out = pipe.infer({name: lb[None]})
                hat_t += time.perf_counter() - t0
                hat = yd.to_image(yd.decode(yd.sort_outputs(out, len(NAMES)), conf=a.conf), s, pad)

                t0 = time.perf_counter()
                cpu = sess.run(None, {'images': lb.astype(np.float32).transpose(2, 0, 1)[None] / 255.0})[0][0]
                cpu_t += time.perf_counter() - t0
                cpu = yd.to_image(cpu[cpu[:, 4] >= a.conf], s, pad)

                score(cpu, gts, cpu_s)
                score(hat, gts, hat_s)

    n = max(1, len(images))
    print('%d images, %d labelled objects (%s), threshold %.2f'
          % (len(images), sum(gt_per_class), ', '.join('%s %d' % (c, k) for c, k in zip(NAMES, gt_per_class)), a.conf))
    report('CPU', cpu_s, cpu_t / n * 1000)
    report('AI HAT', hat_s, hat_t / n * 1000)
    print('recall per class   CPU: %s' % ', '.join('%s %.2f' % (c, cpu_s['per_class_tp'][i] / max(1, gt_per_class[i])) for i, c in enumerate(NAMES)))
    print('                AI HAT: %s' % ', '.join('%s %.2f' % (c, hat_s['per_class_tp'][i] / max(1, gt_per_class[i])) for i, c in enumerate(NAMES)))


if __name__ == '__main__':
    main()
