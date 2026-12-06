import math

from campus_delivery_navigation.robot_obstacle_scan import ray_box_ranges, relative
import numpy as np


ANGLES = -math.pi + 2 * math.pi / 360 * np.arange(360)


def _ray(deg):
    return int(round((math.radians(deg) + math.pi) / (2 * math.pi / 360)))


def test_box_ahead_is_hit_at_its_near_face():
    # agile body (0.42 x 0.32) 3 m ahead, seen by heavy
    r = ray_box_ranges(ANGLES, [(3.0, 0.0, 0.0, 0.42, 0.32)], 8.0)
    assert abs(r[_ray(0)] - (3.0 - 0.21)) < 1e-6
    assert np.isinf(r[_ray(180) % 360])
    assert np.isinf(r[_ray(90)])
    assert np.isfinite(r).sum() >= 4          # several rays hit it, not just one


def test_rotated_box_and_range_limit():
    r = ray_box_ranges(ANGLES, [(0.0, 2.0, math.pi / 2, 1.0, 0.75)], 8.0)
    assert abs(r[_ray(90)] - (2.0 - 0.5)) < 1e-6   # rotated 90 deg: length along y
    far = ray_box_ranges(ANGLES, [(20.0, 0.0, 0.0, 1.0, 0.75)], 8.0)
    assert np.isinf(far).all()


def test_box_containing_the_sensor_is_ignored():
    r = ray_box_ranges(ANGLES, [(0.1, 0.0, 0.0, 1.0, 0.75)], 8.0)
    assert np.isinf(r).all()


def test_nearest_of_two_boxes_wins():
    boxes = [(5.0, 0.0, 0.0, 1.0, 1.0), (2.0, 0.0, 0.0, 1.0, 1.0)]
    r = ray_box_ranges(ANGLES, boxes, 8.0)
    assert abs(r[_ray(0)] - 1.5) < 1e-6


def test_relative_pose():
    # robot at (1, 1) facing +y; other at (1, 4) -> 3 m straight ahead
    x, y, yaw = relative((1.0, 1.0, math.pi / 2), (1.0, 4.0, math.pi / 2))
    assert abs(x - 3.0) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9
