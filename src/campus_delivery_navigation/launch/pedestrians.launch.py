"""
Walking students for navigation tests (madde 4); start after the simulation is running.

ros2 launch campus_delivery_navigation pedestrians.launch.py
ros2 launch campus_delivery_navigation pedestrians.launch.py config:=/path/to/my_peds.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration('world')
    default_cfg = os.path.join(get_package_share_directory('campus_delivery_navigation'),
                               'config', 'pedestrians.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='south_campus'),
        DeclareLaunchArgument('config', default_value=default_cfg),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='pedestrian_service_bridge', output='screen',
             arguments=[['/world/', world, '/create@ros_gz_interfaces/srv/SpawnEntity'],
                        ['/world/', world, '/set_pose@ros_gz_interfaces/srv/SetEntityPose']]),
        Node(package='campus_delivery_navigation', executable='pedestrian_sim',
             name='pedestrian_sim', output='screen',
             parameters=[{'use_sim_time': True, 'world': world,
                          'config': LaunchConfiguration('config')}]),
    ])
