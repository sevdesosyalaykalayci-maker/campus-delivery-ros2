import math

from campus_delivery_navigation.closure_manager import (barrier_segments, outline,
                                                        point_segment_distance, segment_pose)
from campus_delivery_navigation.plan_executor import robot_locations
import pytest
import yaml


def test_outline_closes_the_polygon():
    segs = outline([(0, 0), (2, 0), (2, 1)])
    assert segs == [(0, 0, 2, 0), (2, 0, 2, 1), (2, 1, 0, 0)]


def test_explicit_barriers_win_over_outline():
    zone = {'polygon': [[0, 0], [1, 0], [1, 1], [0, 1]], 'barriers': [[0, 0, 1, 0]]}
    assert barrier_segments(zone) == [(0.0, 0.0, 1.0, 0.0)]
    assert len(barrier_segments({'polygon': zone['polygon']})) == 4


def test_segment_pose():
    x, y, yaw, length = segment_pose((0.0, 0.0, 0.0, 2.0))
    assert (x, y, length) == (0.0, 1.0, 2.0)
    assert yaw == pytest.approx(math.pi / 2)


def test_point_segment_distance():
    seg = (0.0, 0.0, 4.0, 0.0)
    assert point_segment_distance(2.0, 1.5, seg) == pytest.approx(1.5)
    assert point_segment_distance(-3.0, 4.0, seg) == pytest.approx(5.0)   # beyond the end
    assert point_segment_distance(1.0, 1.0, (1.0, 0.0, 1.0, 0.0)) == pytest.approx(1.0)


def test_closures_yaml_barriers_are_valid():
    import os
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'closures.yaml')
    with open(path) as f:
        zones = yaml.safe_load(f)['zones']
    for name, zone in zones.items():
        for seg in barrier_segments(zone):
            assert len(seg) == 4 and segment_pose(seg)[3] > 0.3, name


def test_robot_locations_use_bays():
    locs = {'dc': {'pose': [0, 0, 0], 'bays': {'heavy': [-2, 0, 1.0]}},
            'lib': {'pose': [5, 5, 0]}}
    assert robot_locations(locs, 'heavy') == {'dc': (-2, 0, 1.0), 'lib': (5, 5, 0)}
    assert robot_locations(locs, 'agile') == {'dc': (0, 0, 0), 'lib': (5, 5, 0)}


def test_robot_locations_extra_bays_and_layout_priority():
    locs = {'dc': {'pose': [0, 0, 0]}, 'lib': {'pose': [5, 5, 0], 'bays': {'agile': [6, 5, 0]}}}
    extra = {'dc': {'heavy': [-2, 0, 1.0], 'agile': [2, 0, 1.0]},
             'lib': {'agile': [9, 9, 9]}}
    assert robot_locations(locs, 'heavy', extra) == {'dc': (-2, 0, 1.0), 'lib': (5, 5, 0)}
    # campus_layout.yaml bays (Task 1) win over config/bays.yaml
    assert robot_locations(locs, 'agile', extra) == {'dc': (2, 0, 1.0), 'lib': (6, 5, 0)}


def test_bays_yaml_distribution_center_side_by_side():
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'bays.yaml')) as f:
        dc = yaml.safe_load(f)['bays']['distribution_center']
    with open(os.path.join(here, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        bx, by, sx, sy = yaml.safe_load(f)['buildings']['distribution_center'][:4]
    (hx, hy, _), (ax, ay, _) = dc['heavy'], dc['agile']
    # heavy circumscribed 0.67 + agile 0.31 + 1 m free between them
    assert math.hypot(hx - ax, hy - ay) > 0.67 + 0.31 + 1.0
    # both outside the depot building (Task 1's layout) with room for the body: footprint
    # half length (heavy 0.53, agile 0.24) + 0.8 m to the nearest wall
    for (x, y, _), half in ((dc['heavy'], 0.53), (dc['agile'], 0.24)):
        assert max(abs(x - bx) - sx / 2, abs(y - by) - sy / 2) > half + 0.8


def test_nav_goal_active():
    from campus_delivery_navigation.plan_executor import nav_goal_active
    # action_msgs/GoalStatus: 1 accepted, 2 executing, 3 canceling, 4 succeeded, 6 aborted
    assert nav_goal_active([4, 2])
    assert not nav_goal_active([4, 6, 5])
    assert not nav_goal_active([])
