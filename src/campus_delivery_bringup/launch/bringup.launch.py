"""
Start everything: Gazebo + both robots, SLAM + map merger, Nav2 x2, fleet manager, RViz.

ros2 launch campus_delivery_bringup bringup.launch.py
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false   # headless
ros2 launch campus_delivery_bringup bringup.launch.py nav:=false              # mapping only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(pkg, name, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), 'launch', name)),
        launch_arguments=args.items())


def generate_launch_description():
    gui, rviz, nav, fleet = (LaunchConfiguration(n) for n in ('gui', 'rviz', 'nav', 'fleet'))
    rviz_cfg = os.path.join(get_package_share_directory('campus_delivery_bringup'),
                            'rviz', 'campus_delivery.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('nav', default_value='true', description='start Nav2'),
        DeclareLaunchArgument('fleet', default_value='true', description='start fleet_manager'),

        # odometry TF comes from the EKF (wheel odometry + IMU gyro), not from Gazebo
        _include('campus_delivery_gazebo', 'sim.launch.py', gui=gui, odom_tf='false'),
        _include('campus_delivery_slam', 'odometry.launch.py'),
        # give Gazebo a few seconds to spawn the robots before SLAM / Nav2 look up TF
        TimerAction(period=5.0, actions=[_include('campus_delivery_slam', 'slam.launch.py')]),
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
