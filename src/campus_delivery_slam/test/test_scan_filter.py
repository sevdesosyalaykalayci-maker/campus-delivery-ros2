import math

from campus_delivery_slam.robot_scan_filter import _compose, _relative, mask_boxes
import numpy as np


def test_only_rays_ending_on_the_other_robot_are_removed():
    # 4 rays: +x, +y, -x, -y ; another robot (1 m x 0.6 m) centred 3 m ahead
    ranges = np.array([2.8, 5.0, 3.0, np.inf], dtype=np.float32)
    hit = mask_boxes(ranges, 0.0, math.pi / 2, [(3.0, 0.0, 0.0, 1.0, 0.6)])
    assert hit.tolist() == [True, False, False, False]


def test_rotated_box():
    # box 2 m long along +y (yaw 90 deg) centred at (0, 3): ray along +y hitting at 2.2 m
    ranges = np.array([2.2, 2.2], dtype=np.float32)
    hit = mask_boxes(ranges, math.pi / 2, math.pi / 2, [(0.0, 3.0, math.pi / 2, 2.0, 0.4)])
    assert hit.tolist() == [True, False]


def test_compose_relative_roundtrip():
    a, b = (1.0, 2.0, 0.7), (-3.0, 0.5, -1.2)
    x, y, yaw = _relative(a, _compose(a, b))
    assert abs(x - b[0]) < 1e-9 and abs(y - b[1]) < 1e-9 and abs(yaw - b[2]) < 1e-9
