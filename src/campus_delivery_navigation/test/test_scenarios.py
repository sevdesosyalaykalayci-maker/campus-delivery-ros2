import math

from campus_delivery_interfaces.msg import PlanStop
from campus_delivery_navigation.closure_manager import parse_command, rasterize
from campus_delivery_navigation.nav_metrics import (box_outline, EventCounter, path_deviation,
                                                    rect_distance)
from campus_delivery_navigation.pedestrian_sim import may_step, walk
from campus_delivery_navigation.plan_executor import onboard_after, plan_to_waypoints
from campus_delivery_navigation.speed_zone_manager import parse_zone_command
import numpy as np
import pytest


# ---- closures ------------------------------------------------------------------------
def test_rasterize_marks_only_inside_polygon():
    g = rasterize([[(1.0, 1.0), (3.0, 1.0), (3.0, 2.0), (1.0, 2.0)]], (0.0, 0.0), 50, 30, 0.1)
    assert g.shape == (30, 50)
    assert g[15, 20] == 100            # (2.05, 1.55) inside
    assert g[5, 5] == 0 and g[25, 45] == 0
    assert (g == 100).sum() == 20 * 10


def test_parse_command():
    zones = {'a': [], 'square_center': []}
    assert parse_command('close:a', zones) == ('close', 'a')
    assert parse_command(' open:square_center ', zones) == ('open', 'square_center')
    assert parse_command('a', zones) == ('close', 'a')
    with pytest.raises(ValueError):
        parse_command('close:nope', zones)
    with pytest.raises(ValueError):
        parse_command('toggle:a', zones)


# ---- pedestrians ---------------------------------------------------------------------
def test_walk_goes_there_and_back():
    wps = [(0.0, 0.0), (4.0, 0.0)]
    assert walk(wps, 1.0, 0.0)[:2] == (0.0, 0.0)
    x, y, yaw = walk(wps, 1.0, 1.0)
    assert abs(x - 1.0) < 1e-9 and abs(yaw) < 1e-9
    x, y, yaw = walk(wps, 1.0, 5.0)    # turned back at 4 s
    assert abs(x - 3.0) < 1e-9 and abs(abs(yaw) - math.pi) < 1e-9
    assert abs(walk(wps, 1.0, 8.0)[0]) < 1e-9


# ---- executor ------------------------------------------------------------------------
def test_plan_to_waypoints_merges_consecutive_same_location():
    locs = {'dc': (0.0, 0.0, 0.0), 'lib': (5.0, 1.0, 1.57)}
    wps = plan_to_waypoints(['dc', 'dc', 'lib', 'dc'], locs)
    assert [w.location for w in wps] == ['dc', 'lib', 'dc']
    assert wps[0].stops == [0, 1] and wps[2].stops == [3]
    with pytest.raises(KeyError):
        plan_to_waypoints(['mars'], locs)


def test_onboard_after():
    stops = [(PlanStop.PICKUP, 'r1'), (PlanStop.PICKUP, 'r2'), (PlanStop.DROPOFF, 'r1')]
    assert onboard_after(stops, 0) == []
    assert onboard_after(stops, 2) == ['r1', 'r2']
    assert onboard_after(stops, 3) == ['r2']


# ---- metrics -------------------------------------------------------------------------
def test_rect_distance_and_outline():
    d = rect_distance(np.array([0.0, 1.0, 1.0]), np.array([0.0, 0.0, 1.0]), 1.0, 0.5)
    assert np.allclose(d, [0.0, 0.5, math.hypot(0.5, 0.75)])
    ox, oy = box_outline(3.0, 0.0, 0.0, 1.0, 0.5)
    assert abs(ox.min() - 2.5) < 1e-9 and abs(oy.max() - 0.25) < 1e-9


def test_path_deviation():
    a = [(x * 0.1, 0.0) for x in range(50)]
    b = [(x * 0.1, 1.0 if 20 < x < 30 else 0.0) for x in range(50)]
    assert path_deviation(a, a) == 0.0
    assert abs(path_deviation(b, a) - 1.0) < 1e-9


def test_event_counter_counts_each_approach_once():
    c = EventCounter(0.03, 0.10)
    for v in [0.5, 0.02, 0.01, 0.05, 0.02, 0.2, 0.01]:
        c.update(v)
    assert c.count == 2


# ---- speed zones ---------------------------------------------------------------------
def test_rasterize_values_lowest_wins_on_overlap():
    big = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    small = [(1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0)]
    for order in ((big, 60, small, 40), (small, 40, big, 60)):
        g = rasterize([order[0], order[2]], (0.0, 0.0), 50, 50, 0.1, [order[1], order[3]])
        assert g[35, 35] == 60 and g[15, 15] == 40 and g[45, 45] == 0


def test_parse_zone_command():
    zones = {'campus_square': {}}
    assert parse_zone_command('enable:campus_square', zones) == ('enable', 'campus_square')
    assert parse_zone_command('disable: campus_square', zones) == ('disable', 'campus_square')
    for bad in ('campus_square', 'close:campus_square', 'enable:nope'):
        with pytest.raises(ValueError):
            parse_zone_command(bad, zones)


def test_speed_zones_config_is_valid():
    import pathlib
    import yaml
    cfg = yaml.safe_load((pathlib.Path(__file__).resolve().parent.parent / 'config' /
                          'speed_zones.yaml').read_text())
    for z in cfg['zones'].values():
        assert 1 <= z['percent'] <= 99 and len(z['polygon']) >= 3


def test_pedestrian_attention():
    robot = [(0.0, 0.0, 0.0, 1.0, 0.75)]           # heavy body at the origin
    # 1.5 m away, looking at the robot: attentive waits, inattentive walks on
    assert not may_step((-1.4, 0.0), (-0.7, 0.0), True, robot, 0.25, 1.2)
    assert may_step((-1.4, 0.0), (-0.7, 0.0), False, robot, 0.25, 1.2)
    # next step would be inside the body: nobody walks through a robot
    assert not may_step((-0.6, 0.0), (0.2, 0.0), False, robot, 0.25, 1.2)
    assert may_step((5.0, 5.0), (5.5, 5.0), True, robot, 0.25, 1.2)


def test_gate_crossings_around_a_stop_and_on_the_way():
    from campus_delivery_navigation.gates import Gate
    from campus_delivery_navigation.plan_executor import add_gate_crossings, target_index
    locs = {'dc': (0.0, 0.0, 0.0), 'cafe': (10.0, 0.0, 0.0), 'lib': (5.0, 5.0, 0.0),
            'far': (5.0, -10.0, 0.0)}
    cafe_gate = Gate('garden', (8.0, 0.0), (1.0, 0.0), 0.8, ((8.0, -3.0), (8.0, 3.0)))
    corridor = Gate('corr', (5.0, -5.0), (0.0, 1.0), 0.84, ((3.0, -5.0), (7.0, -5.0)))
    wps = add_gate_crossings(plan_to_waypoints(['dc', 'cafe', 'lib', 'far'], locs),
                             {'cafe': cafe_gate}, [corridor], 1.5, start=(0.0, 0.0))
    assert [w.location for w in wps] == [
        'dc', 'cafe:gate_in', 'cafe:gate_in', 'cafe', 'cafe:gate_out', 'cafe:gate_out', 'lib',
        'corr:cross', 'corr:cross', 'far']
    # in: west of the gate -> east, both facing east; out: the other way, facing west
    assert [w.pose for w in wps[1:3]] == [(6.5, 0.0, 0.0), (9.5, 0.0, 0.0)]
    assert [w.pose[:2] for w in wps[4:6]] == [(9.5, 0.0), (6.5, 0.0)]
    assert abs(abs(wps[4].pose[2]) - math.pi) < 1e-9
    # corridor crossed southwards on lib -> far
    assert [w.pose[:2] for w in wps[7:9]] == [(5.0, -3.5), (5.0, -6.5)]
    assert [w.aux for w in wps] == [False, True, True, False, True, True, False, True, True,
                                    False]
    # status / plan_execution name the real stop while driving to a gate pose
    assert [target_index(wps, i) for i in range(10)] == [0, 3, 3, 3, 6, 6, 6, 9, 9, 9]
    # robot already inside the yard: no way in; last stop: it still leaves straight
    last = add_gate_crossings(plan_to_waypoints(['cafe'], locs), {'cafe': cafe_gate}, [],
                              1.5, start=(9.0, 1.0), locations=locs)
    assert [w.location for w in last] == ['cafe', 'cafe:gate_out', 'cafe:gate_out']
    assert [w.pose[:2] for w in last[1:]] == [(9.5, 0.0), (6.5, 0.0)]
    # while it drives out, plan_execution still names the cafe (the last real stop)
    assert [target_index(last, i) for i in range(4)] == [0, 0, 0, 0]


def test_a_plan_that_starts_behind_a_gate_leaves_through_it_first():
    """Depot mode: one plan per place, the next one starts where the last one ended."""
    from campus_delivery_navigation.gates import Gate
    from campus_delivery_navigation.plan_executor import add_gate_crossings
    locs = {'cafe': (10.0, 0.0, 0.0), 'lib': (5.0, 5.0, 0.0)}
    gates = {'cafe': Gate('garden', (8.0, 0.0), (1.0, 0.0), 0.8, ((8.0, -3.0), (8.0, 3.0)))}

    def names(start):
        wps = add_gate_crossings(plan_to_waypoints(['lib'], locs), gates, [], 1.5, start, locs)
        return [w.location for w in wps]
    assert names((10.0, 0.0)) == ['cafe:gate_out', 'cafe:gate_out', 'lib']
    assert names((6.5, 0.0)) == ['lib']          # outside, where the way out ends
    assert names((20.0, 0.0)) == ['lib']         # same side of the gate line, but far away
    assert names(None) == ['lib']                # position unknown
