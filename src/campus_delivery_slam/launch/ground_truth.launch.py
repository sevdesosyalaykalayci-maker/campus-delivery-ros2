"""
Evaluation: Gazebo ground truth -> /<ns>/ground_truth/odom, and the localization error node.

Start it next to a running simulation (sim.launch.py or bringup.launch.py):

ros2 launch campus_delivery_slam ground_truth.launch.py                      # bridge + error
ros2 launch campus_delivery_slam ground_truth.launch.py error:=false         # bridge only
ros2 launch campus_delivery_slam ground_truth.launch.py log_dir:=~/deney1    # CSV folder
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('campus_delivery_slam'),
                       'config', 'bridge_ground_truth.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('error', default_value='true',
                              description='start the localization_error node'),
        DeclareLaunchArgument('log_dir', default_value='~/campus_delivery_logs',
                              description="CSV folder ('none' = no CSV)"),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ground_truth_bridge',
             parameters=[{'config_file': cfg, 'use_sim_time': True}], output='screen'),
        Node(package='campus_delivery_slam', executable='localization_error',
             name='localization_error', output='screen',
             parameters=[{'use_sim_time': True, 'log_dir': LaunchConfiguration('log_dir')}],
             condition=IfCondition(LaunchConfiguration('error'))),
    ])
