import math

from campus_delivery_slam.pose_error import (
    ErrorStats, pose_error, wrap_angle, yaw_from_quaternion)
import pytest

DEG = math.pi / 180.0


def test_same_pose_is_zero():
    e = pose_error((-12.5, -8.0, 0.3), (-12.5, -8.0, 0.3))
    assert e.xy == 0.0 and e.yaw == 0.0 and e.along == 0.0 and e.cross == 0.0


def test_wrap_across_pi():
    # 179 deg vs -179 deg are 2 deg apart, not 358 deg
    e = pose_error((0.0, 0.0, 179 * DEG), (0.0, 0.0, -179 * DEG))
    assert e.yaw == pytest.approx(-2 * DEG)


@pytest.mark.parametrize('a, expected', [
    (0.0, 0.0), (math.pi / 2, math.pi / 2), (3 * math.pi, -math.pi),
    (-3 * math.pi / 2, math.pi / 2), (2 * math.pi + 0.1, 0.1)])
def test_wrap_angle(a, expected):
    assert wrap_angle(a) == pytest.approx(expected)
    assert -math.pi <= wrap_angle(a) < math.pi


def test_hand_example_3_4_5():
    # estimate 3 m east, 4 m north of the true pose -> 5 m error
    e = pose_error((3.0, 4.0, 0.0), (0.0, 0.0, 0.0))
    assert (e.dx, e.dy, e.xy) == pytest.approx((3.0, 4.0, 5.0))


def test_body_frame_robot_facing_north():
    # robot faces +y (yaw 90 deg); estimate is 1 m further north -> 1 m AHEAD, 0 lateral
    e = pose_error((0.0, 1.0, 90 * DEG), (0.0, 0.0, 90 * DEG))
    assert (e.along, e.cross) == pytest.approx((1.0, 0.0), abs=1e-12)
    # estimate 1 m to the west of a north-facing robot -> 1 m to its LEFT
    e = pose_error((-1.0, 0.0, 90 * DEG), (0.0, 0.0, 90 * DEG))
    assert (e.along, e.cross) == pytest.approx((0.0, 1.0), abs=1e-12)


def test_yaw_from_quaternion():
    half = 0.5 * 30 * DEG
    assert yaw_from_quaternion(0.0, 0.0, math.sin(half), math.cos(half)) == \
        pytest.approx(30 * DEG)


def test_error_stats():
    st = ErrorStats()
    assert math.isnan(st.rmse)
    for e in (3.0, -4.0):
        st.add(e)
    # mean |e| = 3.5, RMSE = sqrt((9 + 16) / 2), max |e| = 4
    assert (st.n, st.mean, st.rmse, st.max) == pytest.approx((2, 3.5, math.sqrt(12.5), 4.0))
