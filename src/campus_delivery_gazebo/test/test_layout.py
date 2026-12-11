"""Checks on config/campus_layout.yaml and on the world generated from it."""
import importlib.util
import itertools
import math
import pathlib

import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent
LAYOUT = yaml.safe_load((PKG / 'config' / 'campus_layout.yaml').read_text())

# Robot bodies [length, width] in metres (campus_delivery_description).  A stop or spawn
# point must keep the robot's circumscribed circle this far from every obstacle.
BODIES = {'heavy': (1.00, 0.75), 'agile': (0.42, 0.32)}
CLEARANCE = 0.5
# Two bays of one place must be further apart than the traffic rule's conflict distance:
# circumscribed radii (robots.yaml) + margin (traffic.py).
MIN_BAY_DISTANCE = 0.67 + 0.31 + 0.30


def radius(robot):
    length, width = BODIES[robot]
    return math.hypot(length / 2, width / 2)


def obstacle_boxes():
    """Name -> (x_min, y_min, x_max, y_max), a box around each obstacle (never smaller)."""
    boxes = {}
    for name, (x, y, sx, sy, _) in LAYOUT['buildings'].items():
        boxes[name] = (x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2)
    for name, (x1, y1, x2, y2, th, _) in LAYOUT['walls'].items():
        h = th / 2
        boxes[name] = (min(x1, x2) - h, min(y1, y2) - h, max(x1, x2) + h, max(y1, y2) + h)
    for i, (x, y) in enumerate(LAYOUT['trees']):
        boxes[f'tree_{i}'] = (x - 0.25, y - 0.25, x + 0.25, y + 0.25)
    bench = math.hypot(0.8, 0.25)   # half diagonal of the 1.6 x 0.5 m bench: any yaw fits
    for i, (x, y, _) in enumerate(LAYOUT['benches']):
        boxes[f'bench_{i}'] = (x - bench, y - bench, x + bench, y + bench)
    return boxes


def box_distance(x, y, box):
    x_min, y_min, x_max, y_max = box
    return math.hypot(max(x_min - x, 0.0, x - x_max), max(y_min - y, 0.0, y - y_max))


def robot_points():
    """(label, robot, x, y): every place a robot stops or starts."""
    points = []
    for name, loc in LAYOUT['locations'].items():
        bays = loc.get('bays', {})
        for robot, (x, y, _) in bays.items():
            points.append((f'{name} bay {robot}', robot, x, y))
        if not bays:
            # the biggest robot that may go there
            robot = 'agile' if loc.get('narrow_only') else 'heavy'
            x, y, _ = loc['pose']
            points.append((name, robot, x, y))
    for robot, entry in LAYOUT['robots'].items():
        x, y, _ = entry['spawn']
        points.append((f'{robot} spawn', robot, x, y))
    return points


def test_bays_are_for_known_robots():
    for name, loc in LAYOUT['locations'].items():
        for robot, pose in loc.get('bays', {}).items():
            assert robot in LAYOUT['robots'], f'{name}: unknown robot "{robot}"'
            assert len(pose) == 3, f'{name} bay {robot}: expected [x, y, yaw]'


def test_robot_points_are_clear_of_obstacles():
    b = LAYOUT['boundary']
    boxes = obstacle_boxes()
    for label, robot, x, y in robot_points():
        need = radius(robot) + CLEARANCE
        assert b['x_min'] + need <= x <= b['x_max'] - need, f'{label}: too close to the boundary'
        assert b['y_min'] + need <= y <= b['y_max'] - need, f'{label}: too close to the boundary'
        for obstacle, box in boxes.items():
            gap = box_distance(x, y, box)
            assert gap >= need, f'{label}: {gap:.2f} m from {obstacle}, needs {need:.2f} m'


def test_bays_of_one_place_are_apart():
    for name, loc in LAYOUT['locations'].items():
        for (r1, p1), (r2, p2) in itertools.combinations(loc.get('bays', {}).items(), 2):
            d = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
            assert d > MIN_BAY_DISTANCE, f'{name}: bays {r1}/{r2} only {d:.2f} m apart'


def test_world_file_matches_layout():
    spec = importlib.util.spec_from_file_location(
        'generate_world', PKG / 'scripts' / 'generate_world.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    world = (PKG / 'worlds' / 'south_campus.sdf').read_text()
    assert world == generator.generate(LAYOUT), \
        'worlds/south_campus.sdf is out of date: run python3 scripts/generate_world.py'
