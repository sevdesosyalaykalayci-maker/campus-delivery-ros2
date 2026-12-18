"""Tests for the real-scale campus world: layout, reachability and the generated SDF."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, 'tools'))
sys.path.insert(0, os.path.join(PKG, 'scripts'))
import build_layout  # noqa: E402, I100  (tools/ and scripts/ are not packages)
import cv2  # noqa: E402
import generate_world  # noqa: E402

LAYOUT_FILE = os.path.join(PKG, 'config', 'campus_layout.yaml')
WORLD_FILE = os.path.join(PKG, 'worlds', 'south_campus.sdf')
# keys used by the other tasks' configs and tests (plan_executor, fleet_manager, ...)
LOCATION_KEYS = {'distribution_center', 'kare_blok', 'library', 'albert_long_hall',
                 'dining_hall', 'engineering', 'student_center', 'garden_cafe'}


@pytest.fixture(scope='module')
def layout():
    with open(LAYOUT_FILE, encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_layout_shape(layout):
    b = layout['boundary']
    with open(os.path.join(PKG, 'data', 'campus_frame.yaml')) as f:
        win = yaml.safe_load(f)['window']
    assert [b[k] for k in ('x_min', 'x_max', 'y_min', 'y_max')] == \
        [win[k] for k in ('x_min', 'x_max', 'y_min', 'y_max')]
    assert len(layout['buildings']) >= 20          # square-only world: 25 boxes
    assert all(len(v) == 6 for v in layout['buildings'].values())
    assert all(len(v) == 6 for v in layout['walls'].values())
    assert set(layout['locations']) == LOCATION_KEYS
    for name, loc in layout['locations'].items():
        x, y, _ = loc['pose']
        assert b['x_min'] < x < b['x_max'] and b['y_min'] < y < b['y_max'], name
        assert loc.get('building'), name
    assert [n for n, v in layout['locations'].items() if v.get('narrow_only')] == ['garden_cafe']
    assert set(layout['locations']['distribution_center']['bays']) == {'heavy', 'agile'}


def test_obstacles_are_seen_by_both_lidars(layout):
    """Both LiDARs (agile 0.26 m, heavy 0.68 m above the ground) must hit every obstacle."""
    assert all(v[4] >= 0.8 for v in layout['buildings'].values())
    assert all(v[5] >= 0.8 for v in layout['walls'].values())


def test_spawns_are_clear_of_the_depot(layout):
    """Known issue 11: robots spawned next to the depot hit its corners."""
    dx, dy, sx, sy, _, yaw = layout['buildings']['distribution_center']
    corners = build_layout.box_corners(dx, dy, sx, sy, yaw)
    for robot in ('heavy', 'agile'):
        x, y, _ = layout['robots'][robot]['spawn']
        assert min(math.hypot(x - cx, y - cy) for cx, cy in corners) > 5.0, robot
    (hx, hy, _), (ax, ay, _) = (layout['robots'][r]['spawn'] for r in ('heavy', 'agile'))
    assert math.hypot(hx - ax, hy - ay) >= 3.0


def test_every_place_is_reachable_as_intended(layout):
    """Heavy reaches every place but the walled cafe garden; agile reaches all of them."""
    cls = cv2.imread(build_layout.CLASSES_FILE, cv2.IMREAD_UNCHANGED)
    g = build_layout.Grid(layout['boundary'], 0.25)
    assert cls is not None and cls.shape == (g.h, g.w)
    reach, f = build_layout.reachable_areas(layout, cls, g)
    assert all(area is not None for area in reach.values()), 'a spawn is not free'
    bad = [(r, n, ok) for r, n, ok, intended in build_layout.reachability_report(layout, reach, f)
           if not intended]
    assert not bad


def test_switchback_has_gentle_bends():
    with open(build_layout.DESIGN_FILE, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)['switchback']
    pts = build_layout.switchback_line(cfg)
    radii = []
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        la, lb, lc = math.dist(b, c), math.dist(a, c), math.dist(a, b)
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if area2 > 1e-6:
            radii.append(la * lb * lc / (2 * area2))     # circumradius of three points
    assert min(radii) > 4.99                               # the map's hairpins: ~3-4 m


def test_garden_gate_and_bollards_leave_the_requested_gap():
    walls = build_layout.enclosure_walls('g', {'center': [0.0, 0.0], 'size': [6.0, 4.0],
                                               'gate_side': '-y', 'gate_width': 0.7,
                                               'thickness': 0.2})
    (ax1, _, ax2, _, th, _), (bx1, _, bx2, _, _, _) = walls['g_my1'], walls['g_my2']
    gap = min(bx1, bx2) - th / 2 - (max(ax1, ax2) + th / 2)
    assert gap == pytest.approx(0.7, abs=1e-3)
    posts = build_layout.bollard_posts('b', {'from': [0.0, 0.0], 'to': [3.0, 0.0], 'gap': 0.7})
    xs = sorted(v[0] for v in posts.values())
    assert max(b - a for a, b in zip(xs, xs[1:])) - 0.25 <= 0.7 + 1e-6


def test_committed_world_matches_the_layout(layout):
    textured = os.path.isfile(os.path.join(PKG, 'worlds', generate_world.GROUND_TEXTURE))
    assert textured
    sdf = generate_world.generate(layout, textured)
    with open(WORLD_FILE) as f:
        assert f.read() == sdf, 'run scripts/generate_world.py'
    world = ET.fromstring(sdf).find('world')
    names = {m.get('name') for m in world.findall('model')}
    assert set(layout['buildings']) <= names
    assert {'ground', 'hedges', 'steps'} <= names
    hedges = next(m for m in world.findall('model') if m.get('name') == 'hedges')
    n_hedges = sum(1 for n in layout['walls'] if n.startswith('hedge_'))
    assert len(hedges.findall('link/collision')) == n_hedges
    assert generate_world.GROUND_TEXTURE in sdf
