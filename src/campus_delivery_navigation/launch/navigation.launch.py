"""
Nav2 for every robot, generated from ONE parameter template.

ros2 launch campus_delivery_navigation navigation.launch.py            # heavy + agile
ros2 launch campus_delivery_navigation navigation.launch.py robots:=agile

For each robot <ns> the nodes run in namespace /<ns>:
controller_server (RPP), planner_server (SmacPlanner2D), behavior_server, bt_navigator,
waypoint_follower, velocity_smoother, lifecycle_manager_navigation
and collision_monitor (collision_monitor:=true).
Plus, once for the fleet (each can be switched off with <arg>:=false):
  robot_obstacle_scan  robot_awareness  other robots -> /<ns>/robots_scan -> costmaps
  traffic_manager      traffic          give-way rule, /<ns>/yielding
  closure_manager (+ costmap_filter_info_server)  keepout   closed paths -> KeepoutFilter
                       and Gazebo fences (closure_mode:=keepout|physical|both)
  speed_zone_manager (+ speed_filter_info_server) speed_zones slow zones -> SpeedFilter
  plan_executor        executor         /fleet/plans -> /<ns>/follow_waypoints
  gate_clearer         gate_clearer     near a narrow gate: clear old marks (global costmap)
  nav_metrics          metrics          CSV in metrics_dir
Velocity chain: controller/behaviors -> cmd_vel_nav -> traffic_manager -> cmd_vel_gated
                -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> /<ns>/cmd_vel
Actions: /<ns>/navigate_to_pose, /<ns>/navigate_through_poses, /<ns>/compute_path_to_pose,
     /<ns>/follow_waypoints
"""
import os
from string import Template
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

NODES = [
    # (package, executable, extra remappings)
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
]
SMOOTHER_IN_GATED = ('cmd_vel', 'cmd_vel_gated')
BT_NAV_TO_POSE = 'navigate_to_pose_pedestrian_aware.xml'


def render_params(ns: str, values: dict) -> str:
    """Fill the template for one robot and return the path of the generated YAML."""
    share = get_package_share_directory('campus_delivery_navigation')
    with open(os.path.join(share, 'config', 'nav2_template.yaml')) as f:
        text = Template(f.read()).substitute(ns=ns, **{k: str(v) for k, v in values.items()})
    # Nodes run in /<ns>, so parameter keys must be rooted at the namespace
    # (same as nav2's RewrittenYaml root_key), e.g. heavy: {controller_server: ...}.
    params = {ns: yaml.safe_load(text)}
    # our behavior tree: wait for pedestrians before backing up / spinning (known issue 17)
    params[ns]['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = \
        os.path.join(share, 'behavior_trees', BT_NAV_TO_POSE)
    out = os.path.join(tempfile.gettempdir(), f'campus_delivery_nav2_{ns}.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    return out


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def _setup(context):
    use_sim_time = _flag(context, 'use_sim_time')
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    awareness, traffic = _flag(context, 'robot_awareness'), _flag(context, 'traffic')
    monitor = _flag(context, 'collision_monitor')
    share = get_package_share_directory('campus_delivery_navigation')
    with open(os.path.join(share, 'config', 'robots.yaml')) as f:
        robot_values = yaml.safe_load(f)
    sim = {'use_sim_time': use_sim_time}

    actions = []
    for ns in robots:
        params = render_params(ns, robot_values[ns])
        nodes = list(NODES)
        if monitor:
            nodes.append(('nav2_collision_monitor', 'collision_monitor', []))
        for pkg, exe, remaps in nodes:
            if exe == 'velocity_smoother':
                remaps = [(SMOOTHER_IN_GATED if traffic and r[0] == 'cmd_vel' else r)
                          for r in remaps
                          if not (monitor and r[0] == 'cmd_vel_smoothed')]
            actions.append(Node(
                package=pkg, executable=exe, name=exe, namespace=ns, output='screen',
                parameters=[params, sim], remappings=remaps))
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', namespace=ns, output='screen',
            parameters=[{**sim, 'autostart': True,
                         'node_names': [exe for _, exe, _ in nodes]}]))

    # every robot in robots.yaml (not only those with Nav2 here) can be an obstacle;
    # a robot without TF is skipped by the node
    every = list(robot_values)
    bodies = [float(v) for r in every for v in robot_values[r]['body']]
    if awareness:
        actions.append(Node(
            package='campus_delivery_navigation', executable='robot_obstacle_scan',
            name='robot_obstacle_scan', output='screen',
            parameters=[{**sim, 'robots': every, 'bodies': bodies}]))
    if traffic:
        actions.append(Node(
            package='campus_delivery_navigation', executable='traffic_manager',
            name='traffic_manager', output='screen',
            parameters=[{**sim, 'robots': robots,
                         'radii': [float(robot_values[r]['robot_radius']) for r in robots],
                         'priorities': [int(robot_values[r]['priority']) for r in robots]}]))
    filter_nodes = []
    if _flag(context, 'keepout'):
        closure_mode = LaunchConfiguration('closure_mode').perform(context)
        world = LaunchConfiguration('gz_world_name').perform(context)
        actions += [
            # Gazebo create / set_pose for the construction fences (same services as
            # pedestrians.launch.py bridges; a duplicate bridge is harmless: a second
            # create of the same name just fails and set_pose is idempotent)
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name='closure_service_bridge', output='screen',
                 arguments=[f'/world/{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                            f'/world/{world}/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
                 condition=IfCondition(str(closure_mode != 'keepout'))),
            Node(package='campus_delivery_navigation', executable='closure_manager',
                 name='closure_manager', output='screen',
                 parameters=[{**sim, 'robots': every, 'mode': closure_mode, 'world': world}]),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='costmap_filter_info_server', output='screen',
                 parameters=[{**sim, 'type': 0, 'filter_info_topic': '/costmap_filter_info',
                              'mask_topic': '/keepout_filter_mask',
                              'base': 0.0, 'multiplier': 1.0}]),
        ]
        filter_nodes.append('costmap_filter_info_server')
    if _flag(context, 'speed_zones'):
        actions += [
            Node(package='campus_delivery_navigation', executable='speed_zone_manager',
                 name='speed_zone_manager', output='screen', parameters=[sim]),
            Node(package='nav2_map_server', executable='costmap_filter_info_server',
                 name='speed_filter_info_server', output='screen',
                 parameters=[{**sim, 'type': 1, 'filter_info_topic': '/speed_filter_info',
                              'mask_topic': '/speed_filter_mask',
                              'base': 0.0, 'multiplier': 1.0}]),
        ]
        filter_nodes.append('speed_filter_info_server')
    if filter_nodes:
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_filters', output='screen',
            parameters=[{**sim, 'autostart': True, 'node_names': filter_nodes}]))
    if _flag(context, 'gate_clearer'):
        # robots that fit through a gate: footprint narrower than the narrowest gate (0.80 m)
        fits = [r for r in robots if 2 * min(min(abs(x), abs(y)) for x, y in yaml.safe_load(
            robot_values[r]['footprint'])) < 0.80]
        if fits:
            actions.append(Node(
                package='campus_delivery_navigation', executable='gate_clearer',
                name='gate_clearer', output='screen', parameters=[{**sim, 'robots': fits}]))
    if _flag(context, 'executor'):
        actions.append(Node(
            package='campus_delivery_navigation', executable='plan_executor',
            name='plan_executor', output='screen', parameters=[{**sim, 'robots': robots}]))
    if _flag(context, 'metrics'):
        actions.append(Node(
            package='campus_delivery_navigation', executable='nav_metrics',
            name='nav_metrics', output='screen',
            parameters=[{**sim, 'robots': every, 'bodies': bodies,
                         'output_dir': LaunchConfiguration('metrics_dir').perform(context)}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robots', default_value='heavy,agile'),
        DeclareLaunchArgument('robot_awareness', default_value='true',
                              description='draw the other robots into the costmaps'),
        DeclareLaunchArgument('traffic', default_value='true',
                              description='give-way rule between robots (traffic_manager)'),
        DeclareLaunchArgument('collision_monitor', default_value='true',
                              description='last-moment stop before contact (nav2)'),
        DeclareLaunchArgument('keepout', default_value='true',
                              description='closed paths (closure_manager + KeepoutFilter)'),
        DeclareLaunchArgument('gz_world_name', default_value='south_campus',
                              description='Gazebo <world name> for the fence services '
                                          '(the sim.launch.py "world" arg is the .sdf path)'),
        DeclareLaunchArgument('closure_mode', default_value='both',
                              description='closed paths: keepout (mask only), physical '
                                          '(Gazebo fences only, robots must see them) or both'),
        DeclareLaunchArgument('speed_zones', default_value='true',
                              description='slow zones (speed_zone_manager + SpeedFilter)'),
        DeclareLaunchArgument('gate_clearer', default_value='true',
                              description='clear old marks from the global costmap near '
                                          'narrow gates (robots that fit through them)'),
        DeclareLaunchArgument('executor', default_value='true',
                              description='run /fleet/plans with follow_waypoints'),
        DeclareLaunchArgument('metrics', default_value='true',
                              description='nav_metrics CSV'),
        DeclareLaunchArgument('metrics_dir', default_value='~/.ros/campus_metrics'),
        OpaqueFunction(function=_setup),
    ])
