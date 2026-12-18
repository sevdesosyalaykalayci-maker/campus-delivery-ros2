"""
Per-robot SLAM (slam_toolbox, online async) + known-pose map merger.

TF produced here (shared /tf tree):
map --static--> heavy/map --slam--> heavy/odom  (heavy/odom -> base_footprint: Gazebo)
map --static--> agile/map --slam--> agile/odom
Scans: /<ns>/scan -> robot_scan_filter (other robots removed) -> /<ns>/scan_filtered -> SLAM
Topics: /heavy/map, /agile/map  ->  map_merger  ->  /map  (frame "map")

ros2 launch campus_delivery_slam slam.launch.py
ros2 launch campus_delivery_bringup bringup.launch.py slam_params:=my_overrides.yaml

slam_params (optional): YAML with parameter overrides on top of config/slam_toolbox.yaml,
per robot or for all robots, e.g. for parameter experiments:
    all:   {minimum_travel_distance: 0.2}
    agile: {correlation_search_space_dimension: 1.0}
"""
import os

from ament_index_python.packages import get_package_share_directory
from campus_delivery_slam import robot_specs
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
import yaml


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    gz_share = get_package_share_directory('campus_delivery_gazebo')
    slam_share = get_package_share_directory('campus_delivery_slam')
    with open(os.path.join(gz_share, 'config', 'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)
    # the node runs in /<ns>, so the file's "slam_toolbox:" key would not match it;
    # pass the shared values as a dict instead
    with open(os.path.join(slam_share, 'config', 'slam_toolbox.yaml')) as f:
        base_params = yaml.safe_load(f)['slam_toolbox']['ros__parameters']
    overrides = {}
    override_file = LaunchConfiguration('slam_params').perform(context)
    if override_file:
        with open(os.path.expanduser(override_file)) as f:
            overrides = yaml.safe_load(f) or {}

    actions = []
    for ns in robots:
        x, y, yaw = layout['robots'][ns]['spawn']
        actions += [
            # map -> <ns>/map : each SLAM map starts at the robot's (known) spawn pose
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name=f'{ns}_map_tf',
                 arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                            '--frame-id', 'map', '--child-frame-id', f'{ns}/map'],
                 parameters=[{'use_sim_time': use_sim_time}]),
            Node(package='campus_delivery_slam', executable='robot_scan_filter',
                 name='robot_scan_filter', namespace=ns, output='screen',
                 parameters=[{'use_sim_time': use_sim_time, 'robot': ns,
                              'others': [o for o in robots if o != ns],
                              'footprints': [v for o in robots if o != ns
                                             for v in robot_specs.scan_filter_box(o)]}]),
            LifecycleNode(
                package='slam_toolbox', executable='async_slam_toolbox_node',
                name='slam_toolbox', namespace=ns, output='screen',
                parameters=[{
                    **base_params,
                    **overrides.get('all', {}),
                    **overrides.get(ns, {}),
                    'use_sim_time': use_sim_time,
                    'use_lifecycle_manager': True,
                    'map_frame': f'{ns}/map',
                    'odom_frame': f'{ns}/odom',
                    'base_frame': f'{ns}/base_footprint',
                    'scan_topic': f'/{ns}/scan_filtered',
                    'map_name': f'/{ns}/map',
                    'max_laser_range': robot_specs.laser_range(ns),
                }]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_slam', namespace=ns, output='screen',
                 parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                              'bond_timeout': 0.0, 'node_names': ['slam_toolbox']}]),
        ]
    actions.append(Node(
        package='campus_delivery_slam', executable='map_merger', name='map_merger',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'robots': robots,
                     # merged /map on the robots' SLAM grid (Nav2 plans on it)
                     'resolution': float(overrides.get('all', {}).get(
                         'resolution', base_params['resolution'])),
                     'clear_robot_footprints': False,
                     'robot_footprints': [v for r in robots
                                          for v in robot_specs.scan_filter_box(r)]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robots', default_value='heavy,agile'),
        DeclareLaunchArgument('slam_params', default_value='',
                              description='YAML of parameter overrides (all: / <ns>:)'),
        OpaqueFunction(function=_setup),
    ])
