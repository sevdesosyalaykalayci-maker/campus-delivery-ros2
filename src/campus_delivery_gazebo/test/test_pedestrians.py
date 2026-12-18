"""Tests for the walking people: actor SDF of the launch file and their routes in the world."""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.dirname(PKG)
LAYOUT_FILE = os.path.join(PKG, 'config', 'campus_layout.yaml')
# routes are kept by Görev 3 (navigation tests); the actors are Görev 1's
PEDS_FILE = os.path.join(SRC, 'campus_delivery_navigation', 'config', 'pedestrians.yaml')
CLEARANCE = 0.75        # m between a route and any wall, hedge, building, tree trunk or bench
TRUNK = 0.25            # tree trunk radius (scripts/generate_world.py)


def load_launch():
    spec = importlib.util.spec_from_file_location(
        'pedestrians_launch', os.path.join(PKG, 'launch', 'pedestrians.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def layout():
    with open(LAYOUT_FILE, encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def peds():
    if not os.path.exists(PEDS_FILE):
        pytest.skip('campus_delivery_navigation is not next to this package')
    with open(PEDS_FILE, encoding='utf-8') as f:
        return yaml.safe_load(f)


def seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t = 0.0
    if dx or dy:
        t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)
        t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def box_dist(p, box):
    cx, cy, sx, sy, _, yaw = box
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = (p[0] - cx) * c + (p[1] - cy) * s, -(p[0] - cx) * s + (p[1] - cy) * c
    return math.hypot(max(abs(u) - sx / 2, 0.0), max(abs(v) - sy / 2, 0.0))


def samples(waypoints, step=0.1):
    for a, b in zip(waypoints, waypoints[1:]):
        n = max(1, int(math.dist(a, b) / step))
        for i in range(n + 1):
            yield (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)


def test_actor_sdf():
    mod = load_launch()
    ped = {'speed': 0.9, 'attentive': False, 'waypoints': [[1.0, 2.0], [3.5, -4.0]]}
    root = ET.fromstring(mod.actor_sdf('ped_x', ped, 0.25, '/m/walk.dae'))
    actor = root.find('actor')
    assert actor.get('name') == 'ped_x'
    assert actor.find('skin/filename').text == '/m/walk.dae'
    plugin = actor.find('plugin')
    assert plugin.get('filename') == 'campus_pedestrian_walker'
    assert [float(v) for v in plugin.find('waypoints').text.split()] == [1.0, 2.0, 3.5, -4.0]
    assert float(plugin.find('speed').text) == 0.9
    assert plugin.find('attentive').text == 'false'
    assert plugin.find('robots').text == 'heavy agile'


def test_walking_person_model():
    mesh = os.path.join(PKG, 'models', 'walking_person', 'meshes', 'walk.dae')
    assert os.path.getsize(mesh) > 1_000_000
    assert ET.parse(mesh).getroot().tag.endswith('COLLADA')


def test_routes_inside_and_clear(layout, peds):
    b = layout['boundary']
    walls = list(layout['walls'].values())
    for name, ped in peds['pedestrians'].items():
        assert 0.3 <= ped['speed'] <= 1.6, name
        assert len(ped['waypoints']) >= 2, name
        for p in samples(ped['waypoints']):
            assert b['x_min'] + 1 < p[0] < b['x_max'] - 1, (name, p)
            assert b['y_min'] + 1 < p[1] < b['y_max'] - 1, (name, p)
            for x1, y1, x2, y2, thick, _ in walls:
                assert seg_dist(p, (x1, y1), (x2, y2)) - thick / 2 >= CLEARANCE, (name, p)
            for box in layout['buildings'].values():
                assert box_dist(p, box) >= CLEARANCE, (name, p)
            for tx, ty in layout['trees']:
                assert math.hypot(p[0] - tx, p[1] - ty) - TRUNK >= CLEARANCE, (name, p)
            for bx, by, yaw in layout.get('benches') or []:
                assert box_dist(p, (bx, by, 1.6, 0.5, 0.8, yaw)) >= CLEARANCE, (name, p)


def test_routes_cover_the_world(layout, peds):
    """Pedestrians near the depot exit, on the square and at most delivery places."""
    starts = [p for ped in peds['pedestrians'].values() for p in samples(ped['waypoints'], 1.0)]
    near = [n for n, loc in layout['locations'].items()
            if any(math.dist(p, loc['pose'][:2]) < 25.0 for p in starts)]
    assert len(peds['pedestrians']) >= 8
    assert len(near) >= 6, near
