import math

from campus_delivery_interfaces.msg import PlanStop
from campus_delivery_navigation.closure_manager import parse_command, rasterize
from campus_delivery_navigation.nav_metrics import (box_outline, EventCounter, path_deviation,
                                                    rect_distance)
from campus_delivery_navigation.pedestrian_sim import walk
from campus_delivery_navigation.plan_executor import onboard_after, plan_to_waypoints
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
