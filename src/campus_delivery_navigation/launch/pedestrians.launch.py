"""
Walking students for navigation tests (item 4); start after the simulation is running.

ros2 launch campus_delivery_navigation pedestrians.launch.py
ros2 launch campus_delivery_navigation pedestrians.launch.py config:=/path/to/my_peds.yaml
ros2 launch campus_delivery_navigation pedestrians.launch.py actors:=false   # cylinders

Default: walking people, Görev 1's Gazebo actors (campus_delivery_gazebo
pedestrians.launch.py).  actors:=false: pedestrian_sim's orange cylinders, as before.
Both follow config/pedestrians.yaml the same way (attentive / inattentive) and publish
/pedestrians/poses.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration('world')
    actors = LaunchConfiguration('actors')
    default_cfg = os.path.join(get_package_share_directory('campus_delivery_navigation'),
                               'config', 'pedestrians.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='south_campus'),
        DeclareLaunchArgument('config', default_value=default_cfg),
        DeclareLaunchArgument('actors', default_value='true',
                              description='walking people (Gazebo actors) instead of cylinders'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('campus_delivery_gazebo'), 'launch',
                'pedestrians.launch.py')),
            launch_arguments={'world': world, 'config': LaunchConfiguration('config')}.items(),
            condition=IfCondition(actors)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='pedestrian_service_bridge', output='screen',
             arguments=[['/world/', world, '/create@ros_gz_interfaces/srv/SpawnEntity'],
                        ['/world/', world, '/set_pose@ros_gz_interfaces/srv/SetEntityPose']],
             condition=UnlessCondition(actors)),
        Node(package='campus_delivery_navigation', executable='pedestrian_sim',
             name='pedestrian_sim', output='screen',
             parameters=[{'use_sim_time': True, 'world': world,
                          'config': LaunchConfiguration('config')}],
             condition=UnlessCondition(actors)),
    ])
