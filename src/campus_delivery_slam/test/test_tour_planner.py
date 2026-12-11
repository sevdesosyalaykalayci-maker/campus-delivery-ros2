"""
Tests for tour_planner on a small world.

Walled 30 x 20 m area, one building, a garden whose gate (0.5 m) only the small robot fits
through.
"""
from campus_delivery_slam.map_metrics import GridInfo, reference_occupancy
from campus_delivery_slam.tour_planner import _bfs, _order, plan_tours
import numpy as np
import pytest
from scipy import ndimage

LAYOUT = {
    'boundary': {'x_min': -15.0, 'x_max': 15.0, 'y_min': -10.0, 'y_max': 10.0},
    'buildings': {'b': [-6.0, 0.0, 6.0, 6.0, 5.0]},
    'walls': {'n': [6.0, 6.0, 12.0, 6.0, 0.2, 1.2], 'w': [6.0, 2.0, 6.0, 6.0, 0.2, 1.2],
              'e': [12.0, 2.0, 12.0, 6.0, 0.2, 1.2], 's1': [6.0, 2.0, 8.75, 2.0, 0.2, 1.2],
              's2': [9.25, 2.0, 12.0, 2.0, 0.2, 1.2]},
    'robots': {'heavy': {'spawn': [-10.0, -7.0, 0.0]}, 'agile': {'spawn': [0.0, -7.0, 0.0]}},
}
IN_GARDEN = lambda p: 6.0 < p[0] < 12.0 and 2.0 < p[1] < 6.0   # noqa: E731


@pytest.fixture(scope='module')
def plan():
    return plan_tours(LAYOUT, coverage=0.9, half_width={'heavy': 0.405, 'agile': 0.19},
                      laser_range={'heavy': 20.0, 'agile': 12.0})


def test_only_agile_enters_the_garden(plan):
    assert any(IN_GARDEN(p) for p in plan.points['agile'])
    assert not any(IN_GARDEN(p) for p in plan.points['heavy'])


def test_points_keep_clearance(plan):
    info = GridInfo(0.05, (-15.0, -10.0), (400, 600))
    d = ndimage.distance_transform_edt(~reference_occupancy(LAYOUT, info)) * 0.05
    for pts in plan.points.values():
        for x, y in pts:
            assert d[int((y + 10) / 0.05), int((x + 15) / 0.05)] >= 1.4


def test_coverage_target_reached(plan):
    assert plan.coverage['heavy'] >= 0.9 and plan.coverage['agile'] >= 0.9


def test_bfs_goes_around_a_wall():
    passable = np.ones((5, 5), bool)
    passable[0:4, 2] = False                              # wall with a gap at the bottom row
    assert _bfs(passable, (0, 0))[0, 4] == 4 + 4 + 4      # down 4, across 4, up 4
    passable[4, 2] = False
    assert _bfs(passable, (0, 0))[0, 4] == -1


def test_order_square_is_not_crossed():
    pts = [(0, 0), (0, 1), (1, 0), (1, 1)]                # start at (0, 0)
    order = _order(lambda a, b: abs(pts[a][0] - pts[b][0]) + abs(pts[a][1] - pts[b][1]), 4)
    assert order in ([1, 3, 2], [2, 3, 1])                # around the square, no diagonal
