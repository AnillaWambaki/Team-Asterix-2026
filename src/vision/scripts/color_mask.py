"""HSV colour masking, used to read the arena's colour-coded markers.

OpenCV hue runs 0-179, so red wraps around: pass lower hue > upper hue (e.g.
low=(170, 120, 70), high=(10, 255, 255)) and both ends are masked.
"""

import numpy as np


def hsv_mask(rgb, low, high):
    """Boolean mask of pixels of an RGB uint8 image inside the HSV range."""
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    low, high = np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8)
    if low[0] <= high[0]:
        m = cv2.inRange(hsv, low, high)
    else:  # hue wraps past 179
        a = cv2.inRange(hsv, low, np.array([179, high[1], high[2]], dtype=np.uint8))
        b = cv2.inRange(hsv, np.array([0, low[1], low[2]], dtype=np.uint8), high)
        m = cv2.bitwise_or(a, b)
    return m > 0


def mask_fraction(rgb, low, high):
    """Fraction (0-1) of the image covered by the colour."""
    return float(hsv_mask(rgb, low, high).mean())


def mask_centroid(rgb, low, high, min_fraction=0.002):
    """(cx, cy) in pixels of the coloured pixels, or None if there are too few."""
    m = hsv_mask(rgb, low, high)
    if m.mean() < min_fraction:
        return None
    ys, xs = np.nonzero(m)
    return float(xs.mean()), float(ys.mean())


def gate_status(rgb, low, high, closed_fraction=0.02):
    """'closed' when the gate's stop sign fills enough of the frame, else 'open'."""
    return 'closed' if mask_fraction(rgb, low, high) >= closed_fraction else 'open'
