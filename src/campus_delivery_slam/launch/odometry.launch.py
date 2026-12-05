"""
Per-robot EKF odometry (robot_localization): /<ns>/odom + /<ns>/imu -> /<ns>/odometry/filtered.

Publishes TF <ns>/odom -> <ns>/base_footprint. Start the simulation with odom_tf:=false so
that Gazebo's wheel odometry does not publish the same transform.

ros2 launch campus_delivery_slam odometry.launch.py [robots:=heavy,agile]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    robots = [r for r in LaunchConfiguration('robots').perform(context).split(',') if r]
    with open(os.path.join(get_package_share_directory('campus_delivery_slam'),
                           'config', 'ekf.yaml')) as f:
        base = yaml.safe_load(f)['ekf_filter_node']['ros__parameters']
    return [Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        namespace=ns, output='screen',
        parameters=[{**base, 'use_sim_time': use_sim_time,
                     'map_frame': f'{ns}/map', 'odom_frame': f'{ns}/odom',
                     'world_frame': f'{ns}/odom', 'base_link_frame': f'{ns}/base_footprint',
                     'odom0': f'/{ns}/odom', 'imu0': f'/{ns}/imu'}],
        remappings=[('odometry/filtered', f'/{ns}/odometry/filtered')])
        for ns in robots]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robots', default_value='heavy,agile'),
        OpaqueFunction(function=_setup),
    ])
