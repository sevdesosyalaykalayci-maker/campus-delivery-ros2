import math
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
    gate = 0.80      # garden gate (Görev 1 world, 2026-12-18)
    heavy = render('heavy')['global_costmap']['global_costmap']['ros__parameters']
    agile = render('agile')['global_costmap']['global_costmap']['ros__parameters']
    assert 2 * _inscribed_radius(heavy) > gate
    assert 2 * _inscribed_radius(agile) < gate - 0.2


def test_robots_layer_never_marks_its_inf_rays():
    # inf rays of /<ns>/robots_scan become range_max - eps (8.0); they must only clear
    for ns in ('heavy', 'agile'):
        p = render(ns)
        for cm in ('local_costmap', 'global_costmap'):
            params = p[cm][cm]['ros__parameters']
            assert 'robots_layer' in params['plugins']
            src = params['robots_layer']['robots']
            assert src['topic'] == f'/{ns}/robots_scan'
            assert src['inf_is_valid'] is True
            assert src['obstacle_max_range'] < src['raytrace_max_range'] <= 8.0
            assert params['plugins'].index('robots_layer') < params['plugins'].index(
                'inflation_layer')


def test_robots_yaml_has_traffic_and_body_fields():
    values = yaml.safe_load((PKG / 'config' / 'robots.yaml').read_text())
    # the big robot gives way to the small one (lower number waits; sevde 2026-12-11)
    assert values['heavy']['priority'] < values['agile']['priority']
    for ns in ('heavy', 'agile'):
        length, width = values[ns]['body']
        assert length > 0 and width > 0      # heavy (Panther) is wider than long


def test_footprints_cover_the_real_bodies():
    values = yaml.safe_load((PKG / 'config' / 'robots.yaml').read_text())
    for ns in ('heavy', 'agile'):
        fp = yaml.safe_load(values[ns]['footprint'])
        length, width = values[ns]['body']
        xs, ys = [abs(x) for x, _ in fp], [abs(y) for _, y in fp]
        assert min(xs) >= length / 2 and min(ys) >= width / 2
        # robot_radius is the circumscribed radius of the footprint
        assert abs(values[ns]['robot_radius'] - max(math.hypot(x, y) for x, y in fp)) < 0.02


def test_speed_filter_feeds_this_robots_controller():
    for ns in ('heavy', 'agile'):
        p = render(ns)
        glob = p['global_costmap']['global_costmap']['ros__parameters']
        assert 'speed_filter' in glob['filters']
        topic = glob['speed_filter']['speed_limit_topic']
        assert topic == f'/{ns}/speed_limit'
        assert p['controller_server']['ros__parameters']['speed_limit_topic'] == topic


def test_planner_has_room_for_the_real_scale_world():
    # known issue 12: heavy -> dining_hall needs ~4 M iterations / ~1.4 s offline
    for ns in ('heavy', 'agile'):
        gb = render(ns)['planner_server']['ros__parameters']['GridBased']
        assert gb['max_iterations'] >= 4000000 and gb['max_planning_time'] >= 5.0


def test_stalled_robots_scan_never_stops_the_robot():
    # known issue 13: only the real LiDAR may stop a robot as "invalid source"
    for ns in ('heavy', 'agile'):
        cm = render(ns)['collision_monitor']['ros__parameters']
        assert cm['robots']['source_timeout'] == 0.0
        assert cm['scan'].get('source_timeout', cm['source_timeout']) > 0.0


def test_pedestrian_aware_behavior_tree_waits_first():
    import re
    xml = (PKG / 'behavior_trees' / 'navigate_to_pose_pedestrian_aware.xml').read_text()
    launch = (PKG / 'launch' / 'navigation.launch.py').read_text()
    assert 'navigate_to_pose_pedestrian_aware.xml' in launch
    rr = xml[xml.index('<RoundRobin'):xml.index('</RoundRobin>')]
    order = re.findall(r'<(Sequence|Wait|BackUp|Spin)\b', rr)
    assert order == ['Sequence', 'Wait', 'BackUp', 'Wait', 'Spin']


def test_bt_server_ack_timeout_survives_sim_load():
    # 20 ms aborted agile's goals under load; keep it well above that
    for ns in ('heavy', 'agile'):
        assert render(ns)['bt_navigator']['ros__parameters']['default_server_timeout'] >= 100


def test_nodes_do_not_shadow_rclpy_node_properties():
    # rclpy.Node has read-only properties; assigning one crashes the node at start-up
    import re
    reserved = ('clients', 'services', 'publishers', 'subscriptions', 'timers', 'guards',
                'waitables', 'executor', 'handle')
    for f in (PKG / 'campus_delivery_navigation').glob('*.py'):
        for name in reserved:
            assert not re.search(rf'self\.{name}\s*=', f.read_text()), (f.name, name)
