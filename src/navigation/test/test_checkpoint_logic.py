import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from checkpoint_logic import map_center, yaw_toward  # noqa: E402


def test_map_center_for_axis_aligned_map():
    assert map_center(100, 40, 0.05, -2.0, 1.0, 0.0) == (0.5, 2.0)


def test_map_center_accounts_for_origin_rotation():
    x, y = map_center(2, 4, 0.5, 1.0, 2.0, math.pi / 2)
    assert math.isclose(x, 0.0, abs_tol=1e-12)
    assert math.isclose(y, 2.5, abs_tol=1e-12)


def test_yaw_toward_cardinal_directions():
    assert math.isclose(yaw_toward(0, 0, 1, 0), 0.0)
    assert math.isclose(yaw_toward(0, 0, 0, 1), math.pi / 2)
    assert math.isclose(yaw_toward(0, 0, -1, 0), math.pi)
    assert math.isclose(yaw_toward(0, 0, 0, -1), -math.pi / 2)


def test_yaw_is_zero_when_checkpoint_is_map_center():
    assert yaw_toward(1.0, 2.0, 1.0, 2.0) == 0.0


def test_map_center_rejects_invalid_geometry():
    try:
        map_center(0, 10, 0.05, 0.0, 0.0, 0.0)
    except ValueError as exc:
        assert 'positive' in str(exc)
    else:
        raise AssertionError('invalid map dimensions should be rejected')
