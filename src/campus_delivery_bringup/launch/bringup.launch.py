"""
Start everything: Gazebo + both robots, SLAM + map merger, Nav2 x2, fleet manager, RViz.

ros2 launch campus_delivery_bringup bringup.launch.py
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false   # headless
ros2 launch campus_delivery_bringup bringup.launch.py nav:=false              # mapping only
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true        # NVIDIA GPU
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true      # saved map + AMCL
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station
                                                        # robots start beside the demo station
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(pkg, name, condition=None, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), 'launch', name)),
        launch_arguments=args.items(), condition=condition)


def _check_start(context):
    """SLAM, the map merger and the mapping tour always begin at the spawn poses."""
    start = LaunchConfiguration('start').perform(context)
    saved_map = LaunchConfiguration('localization').perform(context).lower() == 'true'
    if start != 'spawn' and not saved_map:
        raise RuntimeError(f'start:={start} needs localization:=true (saved map)')


def generate_launch_description():
    gui, rviz, nav, fleet = (LaunchConfiguration(n) for n in ('gui', 'rviz', 'nav', 'fleet'))
    rviz_cfg = os.path.join(get_package_share_directory('campus_delivery_bringup'),
                            'rviz', 'campus_delivery.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2'),
        DeclareLaunchArgument('fleet', default_value='true', description='start fleet_manager'),
        DeclareLaunchArgument('localization', default_value='false',
                              description='saved map + AMCL instead of SLAM (Görev 2)'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            get_package_share_directory('campus_delivery_slam'), 'maps', 'campus.yaml'),
            description='saved map .yaml for localization:=true'),
        DeclareLaunchArgument('start', default_value='spawn',
                              description='start poses: spawn (depot) or a name in '
                                          'campus_layout.yaml robots.<robot>.starts, e.g. '
                                          'station (localization:=true only)'),
        OpaqueFunction(function=_check_start),
        DeclareLaunchArgument('use_nvidia', default_value='false',
                              description='Gazebo + RViz on the NVIDIA GPU (hybrid laptops)'),
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1',
                               condition=IfCondition(LaunchConfiguration('use_nvidia'))),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia',
                               condition=IfCondition(LaunchConfiguration('use_nvidia'))),

        # odometry TF comes from the EKF (wheel odometry + IMU gyro), not from Gazebo
        _include('campus_delivery_gazebo', 'sim.launch.py', gui=gui, odom_tf='false',
                 start=LaunchConfiguration('start')),
        _include('campus_delivery_slam', 'odometry.launch.py'),
        # give Gazebo a few seconds to spawn the robots before SLAM / Nav2 look up TF
        # mapping (SLAM + map merger) or localization on a saved map (map_server + AMCL)
        TimerAction(period=5.0, actions=[
            _include('campus_delivery_slam', 'slam.launch.py',
                     condition=UnlessCondition(LaunchConfiguration('localization'))),
            _include('campus_delivery_slam', 'localization.launch.py',
                     condition=IfCondition(LaunchConfiguration('localization')),
                     map=LaunchConfiguration('map'),
                     start=LaunchConfiguration('start'))]),
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('campus_delivery_navigation'),
                    'launch', 'navigation.launch.py')),
                condition=IfCondition(nav))]),
        Node(package='campus_delivery_tasks', executable='fleet_manager', name='fleet_manager',
             parameters=[os.path.join(get_package_share_directory('campus_delivery_tasks'),
                                      'config', 'fleet.yaml'), {'use_sim_time': True}],
             condition=IfCondition(fleet), output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], condition=IfCondition(rviz)),
    ])
