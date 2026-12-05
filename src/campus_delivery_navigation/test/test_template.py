import pathlib
from string import Template

import yaml

PKG = pathlib.Path(__file__).resolve().parent.parent


def render(ns):
    values = yaml.safe_load((PKG / 'config' / 'robots.yaml').read_text())[ns]
    text = Template((PKG / 'config' / 'nav2_template.yaml').read_text()).substitute(
        ns=ns, **{k: str(v) for k, v in values.items()})
    return yaml.safe_load(text)


def test_all_robots_render_with_namespaced_frames():
    for ns in ('heavy', 'agile'):
        p = render(ns)
        local = p['local_costmap']['local_costmap']['ros__parameters']
        glob = p['global_costmap']['global_costmap']['ros__parameters']
        assert local['global_frame'] == f'{ns}/odom'
        assert glob['global_frame'] == 'map'
        assert glob['robot_base_frame'] == f'{ns}/base_footprint'
        assert glob['static_layer']['map_topic'] == '/map'
        assert p['bt_navigator']['ros__parameters']['odom_topic'] == f'/{ns}/odometry/filtered'


def _inscribed_radius(costmap_params):
    fp = yaml.safe_load(costmap_params['footprint'])
    if not fp:
        return costmap_params['robot_radius']
    return min(min(abs(x), abs(y)) for x, y in fp)


def test_heavy_cannot_fit_garden_gate_agile_can():
    gate = 0.70
    heavy = render('heavy')['global_costmap']['global_costmap']['ros__parameters']
    agile = render('agile')['global_costmap']['global_costmap']['ros__parameters']
    assert 2 * _inscribed_radius(heavy) > gate
    assert 2 * _inscribed_radius(agile) < gate - 0.2
