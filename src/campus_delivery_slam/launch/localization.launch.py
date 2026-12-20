"""
Localization on a saved map (Görev 2, H3): nav2_map_server + AMCL for every robot.

Use it INSTEAD of slam.launch.py once the campus has been mapped (save_maps.sh):
ros2 launch campus_delivery_slam localization.launch.py                     # package map
ros2 launch campus_delivery_slam localization.launch.py map:=~/campus_delivery_maps/x/campus.yaml
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true [map:=...]

TF produced here (shared /tf tree), same frames Nav2 already uses:
map --AMCL--> <ns>/odom   (<ns>/odom -> <ns>/base_footprint: EKF, odometry.launch.py)
Topics: map_server publishes the saved map on /map (frame "map", transient local).
Scans: /<ns>/scan -> robot_scan_filter (other robots removed) -> /<ns>/scan_filtered -> AMCL
Initial pose: each robot's spawn pose from campus_layout.yaml (set_initial_pose), or with
start:=<name> its robots.<ns>.starts.<name> pose (same argument as sim.launch.py).
The static map -> <ns>/map (spawn pose) TF of slam.launch.py is kept: robot_scan_filter uses
map -> <ns>/map -> (<ns>/odom taken equal to <ns>/map) as its start-up fallback until the
localizer publishes map -> <ns>/odom.  Without it the filter would wait for AMCL and AMCL for
the filtered scan (deadlock).  Nothing else uses <ns>/map in this mode.
"""
import os

from ament_index_python.packages import get_package_share_directory
from campus_delivery_slam import robot_specs
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    start = LaunchConfiguration('start').perform(context)
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    gz_share = get_package_share_directory('campus_delivery_gazebo')
    slam_share = get_package_share_directory('campus_delivery_slam')
    with open(os.path.join(gz_share, 'config', 'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)
    # the nodes run in /<ns>, so the file's "amcl:" key would not match; pass a dict instead
    with open(os.path.join(slam_share, 'config', 'amcl.yaml')) as f:
        base_params = yaml.safe_load(f)['amcl']['ros__parameters']

    actions = [Node(
        package='nav2_map_server', executable='map_server', name='map_server', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml,
                     'topic_name': '/map', 'frame_id': 'map'}])]
    lifecycle_nodes = ['/map_server']
    for ns in robots:
        spec = layout['robots'][ns]
        x, y, yaw = spec['spawn'] if start == 'spawn' else spec['starts'][start]
        actions += [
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
            Node(package='nav2_amcl', executable='amcl', name='amcl', namespace=ns,
                 output='screen',
                 parameters=[{
                     **base_params,
                     'use_sim_time': use_sim_time,
                     'base_frame_id': f'{ns}/base_footprint',
                     'odom_frame_id': f'{ns}/odom',
                     'scan_topic': f'/{ns}/scan_filtered',
                     'laser_max_range': robot_specs.laser_range(ns),
                     'initial_pose.x': float(x),
                     'initial_pose.y': float(y),
                     'initial_pose.z': 0.0,
                     'initial_pose.yaw': float(yaw),
                 }]),
        ]
        lifecycle_nodes.append(f'/{ns}/amcl')
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'bond_timeout': 0.0,
                     'node_names': lifecycle_nodes}]))
    return actions


def generate_launch_description():
    default_map = os.path.join(get_package_share_directory('campus_delivery_slam'),
                               'maps', 'campus.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robots', default_value='heavy,agile'),
        DeclareLaunchArgument('start', default_value='spawn',
                              description='start poses: spawn or a name in robots.<ns>.starts'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='saved map .yaml (save_maps.sh: <folder>/campus.yaml)'),
        OpaqueFunction(function=_setup),
    ])
