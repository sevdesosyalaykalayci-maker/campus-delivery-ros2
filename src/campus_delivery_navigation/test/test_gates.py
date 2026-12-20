import math
import os

from campus_delivery_navigation.gates import (crossed_gate, crossing_poses, Gate,
                                              gates_from_walls, nearest_gate, stop_gates)
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def _layout():
    with open(os.path.join(HERE, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        return yaml.safe_load(f)


def _wall_clearance(p, walls):
    """Free distance from p to the nearest wall surface."""
    best = math.inf
    for x1, y1, x2, y2, t, *_ in walls.values():
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        s = max(0.0, min(1.0, ((p[0] - x1) * dx + (p[1] - y1) * dy) / L2)) if L2 else 0.0
        best = min(best, math.hypot(p[0] - x1 - s * dx, p[1] - y1 - s * dy) - t / 2)
    return best


def test_gate_between_two_wall_pieces():
    walls = {'yard_mx1': [0.0, 0.0, 2.0, 0.0, 0.2, 1.0],
             'yard_mx2': [3.0, 0.0, 5.0, 0.0, 0.2, 1.0],
             'other': [0.0, 5.0, 5.0, 5.0, 0.2, 1.0]}
    (g,) = gates_from_walls(walls)
    assert g.name == 'yard'
    assert g.center == pytest.approx((2.5, 0.0))
    assert g.gap == pytest.approx(0.8)
    assert abs(g.normal[0]) < 1e-9 and abs(abs(g.normal[1]) - 1.0) < 1e-9


def test_crossing_poses_lie_on_the_axis_and_face_the_far_side():
    g = Gate('g', (0.0, 0.0), (0.0, -1.0), 0.8)          # normal sign does not matter
    near, far = crossing_poses(g, (0.5, 3.0), 1.5)        # going north
    assert near[:2] == pytest.approx((0.0, -1.5)) and far[:2] == pytest.approx((0.0, 1.5))
    assert near[2] == pytest.approx(math.pi / 2) and far[2] == pytest.approx(math.pi / 2)
    near, far = crossing_poses(g, (0.5, -3.0), 1.5)       # going south
    assert near[:2] == pytest.approx((0.0, 1.5)) and far[2] == pytest.approx(-math.pi / 2)


def test_crossed_gate_needs_the_line_to_cut_the_fence():
    walls = {'yard_mx1': [0.0, 0.0, 2.0, 0.0, 0.2, 1.0],
             'yard_mx2': [3.0, 0.0, 5.0, 0.0, 0.2, 1.0]}
    gates = gates_from_walls(walls)
    assert crossed_gate((1.0, -4.0), (4.0, 4.0), gates).name == 'yard'
    assert crossed_gate((-1.0, -4.0), (-1.0, 4.0), gates) is None     # past the fence end
    assert crossed_gate((1.0, -4.0), (4.0, -1.0), gates) is None      # same side


def test_nearest_gate_respects_max_distance():
    g = Gate('g', (10.0, 0.0), (1.0, 0.0), 0.8)
    assert nearest_gate((12.0, 0.0), [g], 6.0) is g
    assert nearest_gate((30.0, 0.0), [g], 6.0) is None
    assert nearest_gate((0.0, 0.0), [], 6.0) is None


def test_garden_gate_is_agile_only_and_both_fit_the_corridor_gate():
    layout = _layout()
    gates = gates_from_walls(layout['walls'])
    assert {g.name for g in gates} >= {'garden_cafe', 'dorm_corridor_gate'}
    with open(os.path.join(HERE, '..', 'config', 'robots.yaml')) as f:
        robots = yaml.safe_load(f)

    def footprint_width(ns):          # narrowest side of the Nav2 footprint
        fp = yaml.safe_load(robots[ns]['footprint'])
        return 2 * min(min(abs(x), abs(y)) for x, y in fp)
    gap = {g.name: g.gap for g in gates}
    # the planner keeps heavy out of the 0.80 m garden gate
    assert footprint_width('agile') + 0.2 < gap['garden_cafe'] < footprint_width('heavy')
    # corridor gate: widened for both robots on 2026-12-20 (Görev 1), 0.4 m or more each side
    assert gap['dorm_corridor_gate'] > footprint_width('heavy') + 0.8


def test_every_narrow_only_stop_gets_a_gate_with_free_crossing_poses():
    layout = _layout()
    at_stop = stop_gates(layout)
    narrow = [n for n, e in layout['locations'].items() if e.get('narrow_only')]
    assert narrow and set(at_stop) == set(narrow)
    for g in gates_from_walls(layout['walls']):
        for toward in ((g.center[0] + g.normal[0], g.center[1] + g.normal[1]),
                       (g.center[0] - g.normal[0], g.center[1] - g.normal[1])):
            for p in crossing_poses(g, toward, 1.5):
                # room for agile's footprint (circumscribed 0.38 m) + margin
                assert _wall_clearance(p, layout['walls']) > 0.38 + 0.5, g.name


def _inside(p, poly):
    x, y, inside = p[0], p[1], False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def test_every_gate_has_an_enabled_slow_zone_around_it():
    layout = _layout()
    with open(os.path.join(HERE, '..', 'config', 'speed_zones.yaml')) as f:
        zones = [z for z in yaml.safe_load(f)['zones'].values() if z['enabled']]
    for g in gates_from_walls(layout['walls']):
        near, far = crossing_poses(g, (g.center[0] + g.normal[0],
                                       g.center[1] + g.normal[1]), 1.5)
        for p in (g.center, near, far):
            assert any(_inside(p, z['polygon']) and z['percent'] <= 50 for z in zones), g.name
