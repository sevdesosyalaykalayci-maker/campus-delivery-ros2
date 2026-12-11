"""
Timed test scenario on top of a running bringup: walking students + scenario_runner.

ros2 launch campus_delivery_bringup bringup.launch.py          # terminal 1
ros2 launch campus_delivery_navigation scenario.launch.py      # terminal 2
ros2 launch campus_delivery_navigation scenario.launch.py scenario:=my.yaml pedestrians:=false

The default scenario (config/scenarios/demo.yaml) sends 6 cargo requests, closes the
square at 60 s (a fence appears in Gazebo with closure_mode both|physical) and opens it at
300 s.  nav_metrics writes one CSV row per goal, so a run is repeatable and comparable.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('campus_delivery_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('pedestrians', default_value='true'),
        DeclareLaunchArgument('scenario', default_value=os.path.join(
            share, 'config', 'scenarios', 'demo.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'pedestrians.launch.py')),
            condition=IfCondition(LaunchConfiguration('pedestrians'))),
        Node(package='campus_delivery_navigation', executable='scenario_runner',
             name='scenario_runner', output='screen',
             parameters=[{'use_sim_time': True, 'scenario': LaunchConfiguration('scenario')}]),
    ])
