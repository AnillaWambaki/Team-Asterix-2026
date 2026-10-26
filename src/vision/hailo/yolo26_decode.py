"""Decode YOLO26 (end-to-end, one2one head) raw outputs into detections.

The Hailo-8L .hef compiled by compile_rdj_yolo26n.sh ends at the six head convolutions
(Hailo Model Zoo yolo26 recipe, no on-chip NMS):
    per stride 8/16/32:  box  [H, W, 4]  left/top/right/bottom distances in grid cells
                         cls  [H, W, C]  class logits (sigmoid is NOT applied on chip)
YOLO26's one2one head is trained NMS-free: take the top-k scores, no NMS needed.
"""

import numpy as np

STRIDES = (8, 16, 32)


def letterbox(rgb, size=640, pad=114):
    """Ultralytics-style letterbox. Returns (uint8 HxWx3, scale, (pad_x, pad_y))."""
    from PIL import Image
    h, w = rgb.shape[:2]
    s = size / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    canvas = np.full((size, size, 3), pad, np.uint8)
    px, py = (size - nw) // 2, (size - nh) // 2
    canvas[py:py + nh, px:px + nw] = np.asarray(Image.fromarray(rgb).resize((nw, nh), Image.BILINEAR))
    return canvas, s, (px, py)


def sort_outputs(outputs, num_classes):
    """{name: array} in any order -> {stride: (box[H,W,4], cls[H,W,C])}, all NHWC."""
    by_stride = {}
    for arr in outputs.values():
        a = np.asarray(arr, dtype=np.float32)
        a = a[0] if a.ndim == 4 else a                  # drop batch
        if a.shape[0] in (4, num_classes) and a.shape[-1] not in (4, num_classes):
            a = a.transpose(1, 2, 0)                    # CHW -> HWC
        stride = 640 // a.shape[0]
        kind = 'box' if a.shape[-1] == 4 else 'cls'
        by_stride.setdefault(stride, {})[kind] = a
    return {s: (v['box'], v['cls']) for s, v in sorted(by_stride.items())}


def decode(heads, conf=0.25, max_det=300):
    """heads {stride: (box, cls)} -> (N, 6) [x1, y1, x2, y2, score, class] in 640x640 space."""
    boxes, scores = [], []
    for stride in STRIDES:
        box, cls = heads[stride]
        h, w = box.shape[:2]
        gy, gx = np.meshgrid(np.arange(h) + 0.5, np.arange(w) + 0.5, indexing='ij')
        d = box.reshape(-1, 4)
        cx, cy = gx.reshape(-1), gy.reshape(-1)
        boxes.append(np.stack([cx - d[:, 0], cy - d[:, 1], cx + d[:, 2], cy + d[:, 3]], 1) * stride)
        scores.append(1.0 / (1.0 + np.exp(-cls.reshape(-1, cls.shape[-1]))))
    boxes, scores = np.concatenate(boxes), np.concatenate(scores)
    best, label = scores.max(1), scores.argmax(1)
    order = np.argsort(-best)[:max_det]
    out = np.concatenate([boxes[order], best[order, None], label[order, None].astype(np.float32)], 1)
    return out[out[:, 4] >= conf]


def to_image(dets, scale, pad):
    """Map detections from the 640x640 letterbox back to the original image."""
    d = dets.copy()
    d[:, [0, 2]] = (d[:, [0, 2]] - pad[0]) / scale
    d[:, [1, 3]] = (d[:, [1, 3]] - pad[1]) / scale
    return d
