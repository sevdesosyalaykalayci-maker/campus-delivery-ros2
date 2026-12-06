"""
Nav2 for every robot, generated from ONE parameter template.

ros2 launch campus_delivery_navigation navigation.launch.py            # heavy + agile
ros2 launch campus_delivery_navigation navigation.launch.py robots:=agile

For each robot <ns> the nodes run in namespace /<ns>:
controller_server (RPP), planner_server (SmacPlanner2D), behavior_server, bt_navigator,
waypoint_follower, velocity_smoother, lifecycle_manager_navigation
Plus, once for the fleet:
  robot_obstacle_scan  (robot_awareness:=true) other robots -> /<ns>/robots_scan -> costmaps
  traffic_manager      (traffic:=true)         give-way rule, /<ns>/yielding
Velocity chain: controller/behaviors -> cmd_vel_nav -> traffic_manager -> cmd_vel_gated
                -> velocity_smoother -> /<ns>/cmd_vel      (traffic:=false: no gate)
Actions: /<ns>/navigate_to_pose, /<ns>/navigate_through_poses, /<ns>/compute_path_to_pose,
     /<ns>/follow_waypoints
"""
import os
from string import Template
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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


def render_params(ns: str, values: dict) -> str:
    """Fill the template for one robot and return the path of the generated YAML."""
    share = get_package_share_directory('campus_delivery_navigation')
    with open(os.path.join(share, 'config', 'nav2_template.yaml')) as f:
        text = Template(f.read()).substitute(ns=ns, **{k: str(v) for k, v in values.items()})
    # Nodes run in /<ns>, so parameter keys must be rooted at the namespace
    # (same as nav2's RewrittenYaml root_key), e.g. heavy: {controller_server: ...}.
    params = {ns: yaml.safe_load(text)}
    out = os.path.join(tempfile.gettempdir(), f'campus_delivery_nav2_{ns}.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    return out


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    awareness = LaunchConfiguration('robot_awareness').perform(context).lower() == 'true'
    traffic = LaunchConfiguration('traffic').perform(context).lower() == 'true'
    share = get_package_share_directory('campus_delivery_navigation')
    with open(os.path.join(share, 'config', 'robots.yaml')) as f:
        robot_values = yaml.safe_load(f)

    actions = []
    for ns in robots:
        params = render_params(ns, robot_values[ns])
        for pkg, exe, remaps in NODES:
            if traffic and exe == 'velocity_smoother':
                remaps = [SMOOTHER_IN_GATED if r[0] == 'cmd_vel' else r for r in remaps]
            actions.append(Node(
                package=pkg, executable=exe, name=exe, namespace=ns, output='screen',
                parameters=[params, {'use_sim_time': use_sim_time}],
                remappings=remaps))
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', namespace=ns, output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                         'node_names': [exe for _, exe, _ in NODES]}]))

    # every robot in robots.yaml (not only those with Nav2 here) can be an obstacle;
    # a robot without TF is skipped by the node
    every = list(robot_values)
    if awareness:
        actions.append(Node(
            package='campus_delivery_navigation', executable='robot_obstacle_scan',
            name='robot_obstacle_scan', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'robots': every,
                         'bodies': [float(v) for r in every for v in robot_values[r]['body']]}]))
    if traffic:
        actions.append(Node(
            package='campus_delivery_navigation', executable='traffic_manager',
            name='traffic_manager', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'robots': robots,
                         'radii': [float(robot_values[r]['robot_radius']) for r in robots],
                         'priorities': [int(robot_values[r]['priority']) for r in robots]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robots', default_value='heavy,agile'),
        DeclareLaunchArgument('robot_awareness', default_value='true',
                              description='draw the other robots into the costmaps'),
        DeclareLaunchArgument('traffic', default_value='true',
                              description='give-way rule between robots (traffic_manager)'),
        OpaqueFunction(function=_setup),
    ])
