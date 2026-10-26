import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import color_mask  # noqa: E402

RED_LOW, RED_HIGH = (170, 120, 70), (10, 255, 255)


def frame(color, fraction):
    img = np.full((100, 100, 3), (40, 90, 40), np.uint8)          # green-ish floor
    img[:, :int(100 * fraction)] = color
    return img


def test_red_wraps_hue_and_ignores_other_colours():
    assert color_mask.mask_fraction(frame((220, 20, 20), 0.3), RED_LOW, RED_HIGH) > 0.29
    assert color_mask.mask_fraction(frame((20, 20, 220), 0.3), RED_LOW, RED_HIGH) < 0.01


def test_gate_status_threshold():
    assert color_mask.gate_status(frame((220, 20, 20), 0.30), RED_LOW, RED_HIGH) == 'closed'
    assert color_mask.gate_status(frame((220, 20, 20), 0.0), RED_LOW, RED_HIGH) == 'open'


def test_centroid():
    cx, cy = color_mask.mask_centroid(frame((220, 20, 20), 0.2), RED_LOW, RED_HIGH)
    assert 5 < cx < 15 and 40 < cy < 60
    assert color_mask.mask_centroid(frame((20, 20, 220), 0.2), RED_LOW, RED_HIGH) is None
