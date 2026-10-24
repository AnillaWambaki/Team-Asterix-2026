#!/usr/bin/env python3
"""Run the compiled YOLO26n waste detector on the AI HAT+ (Hailo-8L), on one image.

Prints the detections and the on-chip inference time. With --onnx, also runs the float
end-to-end ONNX on the CPU on the same image and reports how well the two agree, which
measures what the 8-bit quantization cost.

  python hailo_yolo26_test.py --hef ~/hailo/models/rdj_yolo26n_hailo8l.hef \
      --image frame.ppm --onnx ~/hailo/models/rdj_yolo26n.onnx
"""

import argparse
import os
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import yolo26_decode as yd  # noqa: E402

NAMES = {0: 'metal', 1: 'organic', 2: 'plastic'}


def run_hailo(hef_path, lb, repeats):
    from hailo_platform import (HEF, VDevice, HailoStreamInterface, ConfigureParams,
                                InputVStreamParams, OutputVStreamParams, InferVStreams,
                                FormatType)
    hef = HEF(hef_path)
    with VDevice() as vdev:
        cfg = ConfigureParams.create_from_hef(hef=hef, interface=HailoStreamInterface.PCIe)
        ng = vdev.configure(hef, cfg)[0]
        in_params = InputVStreamParams.make(ng, format_type=FormatType.UINT8)
        out_params = OutputVStreamParams.make(ng, format_type=FormatType.FLOAT32)
        in_name = hef.get_input_vstream_infos()[0].name
        batch = lb[None].astype(np.uint8)                   # NHWC uint8, scaling is on chip
        with InferVStreams(ng, in_params, out_params) as pipe:
            with ng.activate(ng.create_params()):
                outputs = pipe.infer({in_name: batch})     # warm-up
                t0 = time.perf_counter()
                for _ in range(repeats):
                    outputs = pipe.infer({in_name: batch})
                ms = (time.perf_counter() - t0) / repeats * 1000
    return outputs, ms


def run_onnx(onnx_path, lb):
    import onnxruntime as ort
    sess = ort.InferenceSession(onnx_path, providers=['CPUExecutionProvider'])
    x = lb.astype(np.float32).transpose(2, 0, 1)[None] / 255.0
    sess.run(None, {'images': x})
    t0 = time.perf_counter()
    out = sess.run(None, {'images': x})[0][0]              # [300, 6] x1 y1 x2 y2 score cls
    return out, (time.perf_counter() - t0) * 1000


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def show(title, dets, scale, pad, shape):
    print('%s: %d detection(s)' % (title, len(dets)))
    for d in yd.to_image(dets, scale, pad):
        print('   %-8s %.2f  x %4d-%-4d y %4d-%-4d  (image %dx%d)'
              % (NAMES.get(int(d[5]), d[5]), d[4], d[0], d[2], d[1], d[3], shape[1], shape[0]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hef', required=True)
    ap.add_argument('--image', required=True)
    ap.add_argument('--onnx', help='float end-to-end ONNX to compare against (CPU)')
    ap.add_argument('--conf', type=float, default=0.25)
    ap.add_argument('--repeats', type=int, default=20)
    a = ap.parse_args()

    rgb = np.asarray(Image.open(a.image).convert('RGB'))
    lb, scale, pad = yd.letterbox(rgb)

    outputs, ms = run_hailo(a.hef, lb, a.repeats)
    print('Hailo outputs:', {k: tuple(v.shape) for k, v in outputs.items()})
    hailo_dets = yd.decode(yd.sort_outputs(outputs, len(NAMES)), conf=a.conf)
    print('AI HAT inference: %.1f ms per frame (%d runs, excludes decoding)' % (ms, a.repeats))
    show('AI HAT', hailo_dets, scale, pad, rgb.shape)

    if a.onnx:
        cpu_all, cpu_ms = run_onnx(a.onnx, lb)
        cpu_dets = cpu_all[cpu_all[:, 4] >= a.conf]
        print('CPU (float ONNX): %.0f ms per frame' % cpu_ms)
        show('CPU', cpu_dets, scale, pad, rgb.shape)
        if len(cpu_dets) == 0 and len(hailo_dets) == 0:
            print('agreement: both found nothing - use an image with waste items in it')
        else:
            matched = [max((iou(c, h) for h in hailo_dets if h[5] == c[5]), default=0.0) for c in cpu_dets]
            hits = sum(m >= 0.5 for m in matched)
            print('agreement: %d of %d CPU detections found by the AI HAT (same class, IoU >= 0.5), '
                  'AI HAT found %d in total' % (hits, len(cpu_dets), len(hailo_dets)))


if __name__ == '__main__':
    main()
