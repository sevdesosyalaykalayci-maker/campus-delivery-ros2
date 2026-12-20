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
                 'dining_hall', 'engineering', 'student_center', 'garden_cafe',
                 # demo scenario "3 tours" (2026-12-20)
                 'station', 'square', 'square_north', 'parking_lot', 'library_back',
                 'cafe_front'}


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
    for name in ('distribution_center', 'station'):
        assert set(layout['locations'][name]['bays']) == {'heavy', 'agile'}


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


def test_station_start_poses(layout):
    """start:=station: both robots begin near the station, free, apart and with yaw 0."""
    starts = {r: layout['robots'][r]['starts']['station'] for r in ('heavy', 'agile')}
    station = layout['locations']['station']['pose']
    assert math.dist(starts['heavy'][:2], starts['agile'][:2]) >= 3.0
    cls = cv2.imread(build_layout.CLASSES_FILE, cv2.IMREAD_UNCHANGED)
    g = build_layout.Grid(layout['boundary'], 0.25)
    robots = {r: {'spawn': p} for r, p in starts.items()}
    reach, _ = build_layout.reachable_areas({**layout, 'robots': robots}, cls, g)
    for r, (x, y, yaw) in starts.items():
        assert yaw == 0.0 and math.dist((x, y), station[:2]) < 25.0
        assert reach[r] is not None, f'{r} start is not free'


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
    for to in ([3.0, 0.0], [-2.1, 2.8]):                   # along x and diagonal
        posts = build_layout.bollard_posts('b', {'from': [0.0, 0.0], 'to': to, 'gap': 0.7})
        gaps = [clear_gap(a, b) for a, b in zip(posts.values(), list(posts.values())[1:])]
        assert max(gaps) <= 0.7 + 2e-3


def clear_gap(a, b):
    """Clear distance between two consecutive posts [x1, y1, x2, y2, post, h] of a row."""
    ca = ((a[0] + a[2]) / 2, (a[1] + a[3]) / 2)
    cb = ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
    return math.dist(ca, cb) - (a[4] + math.dist(a[:2], a[2:4]))


def test_corridor_gate_lets_both_robots_through(layout):
    """
    Corridor gate: wide enough for both robots (2026-12-20; 0.84 m and agile-only before).

    Each robot needs 0.4 m or more each side: with 0.2 m agile (0.84 m gate) and heavy
    (1.30 m gate) got stuck in sim.  The fence is square to the corridor (the stairs), so
    the robots cross the gate head on.
    """
    with open(build_layout.ROBOTS_FILE) as f:
        robots = yaml.safe_load(f)
    width = {n: 2 * max(abs(p[1]) for p in yaml.safe_load(v['footprint']))
             for n, v in robots.items()}
    w1, w2 = (layout['walls'][f'dorm_corridor_gate_mx{i}'] for i in (1, 2))
    gap = math.dist(w1[2:4], w2[0:2]) - w1[4]          # walls are extended by thickness / 2
    assert gap == pytest.approx(1.80, abs=0.005)
    assert max(width.values()) + 0.8 < gap
    fence = math.atan2(w2[3] - w1[1], w2[2] - w1[0])
    stairs = math.atan2(-17.847 + 6.175, 55.215 - 41.577)   # the long flight (OSM 162852684)
    assert abs(math.cos(fence - stairs)) < 0.02             # square to the corridor


def test_street_furniture_keeps_clear_of_stops(layout):
    """Lamp posts, litter bins and benches are 3 m or more from every stop, bay and spawn."""
    stops = [v['spawn'][:2] for v in layout['robots'].values()]
    for loc in layout['locations'].values():
        stops += [loc['pose'][:2]] + [b[:2] for b in (loc.get('bays') or {}).values()]
    things = [((v[0] + v[2]) / 2, (v[1] + v[3]) / 2) for n, v in layout['walls'].items()
              if n.startswith(('lamp_', 'bin_'))] + [b[:2] for b in layout['benches']]
    assert len(things) > 50
    for p in things:
        assert min(math.dist(p, s) for s in stops) >= 3.0, p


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
