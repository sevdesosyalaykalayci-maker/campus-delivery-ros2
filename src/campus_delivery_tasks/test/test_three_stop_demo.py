import math
import os

from campus_delivery_tasks.three_stop_demo import draw_stops
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))


def _load():
    with open(os.path.join(HERE, '..', 'config', 'three_stop_demo.yaml')) as f:
        cfg = yaml.safe_load(f)
    with open(os.path.join(HERE, '..', '..', 'campus_delivery_gazebo', 'config',
                           'campus_layout.yaml')) as f:
        return cfg, yaml.safe_load(f)['locations']


def test_ten_places_with_a_meeting_point_beside_each():
    cfg, loc = _load()
    assert len(set(cfg['places'])) == 10 and set(cfg['places']) <= set(loc)
    heavy_ok = {p for p in cfg['places'] if not loc[p].get('narrow_only')}
    assert set(cfg['meeting']) == heavy_ok
    for p, pose in cfg['meeting'].items():
        assert 2.5 <= math.dist(pose[:2], loc[p]['pose'][:2]) <= 3.0, p


def test_draw_is_repeatable_and_keeps_the_rules():
    cfg, loc = _load()
    seen, sets = set(), set()
    for seed in range(300):
        d = draw_stops(cfg['places'], loc, seed)
        assert d == draw_stops(cfg['places'], loc, seed)
        stops = {d.heavy, *d.light}
        assert len(stops) == 3 and len(d.light) == 2
        assert d.heavy != 'garden_cafe' and d.light[0] != 'garden_cafe'
        seen |= stops
        sets.add(frozenset(stops))
    assert seen == set(cfg['places']) and len(sets) > 80
