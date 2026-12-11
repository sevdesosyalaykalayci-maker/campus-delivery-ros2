"""
Moving-depot delivery mission: heavy = depot following a schedule, agile = carrier.

Needs the sim + Nav2 + plan_executor running (bringup.launch.py, fleet:=false is fine):

    ros2 launch campus_delivery_tasks mobile_depot.launch.py \
        [mission_file:=...] [distance_matrix_file:=...] [drive_depot:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_mission = os.path.join(get_package_share_directory('campus_delivery_tasks'),
                                   'config', 'mobile_depot.yaml')
    args = {    # name: (default, type)
        'mission_file': (default_mission, str),
        'distance_matrix_file': ('', str),
        'drive_depot': ('true', bool),
        'depot_robot': ('heavy', str),
        'carrier_robot': ('agile', str),
        'rendezvous_radius_m': ('3.0', float),
        'loading_offset_m': ('-2.5', float),
        'depot_offset_m': ('2.5', float),
        'depot_clearance_m': ('2.5', float),
    }
    decls = [DeclareLaunchArgument(k, default_value=v) for k, (v, _) in args.items()]
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=t)
              for k, (_, t) in args.items()}
    params['use_sim_time'] = True
    return LaunchDescription(decls + [
        Node(package='campus_delivery_tasks', executable='mobile_depot_manager',
             name='mobile_depot_manager', parameters=[params], output='screen'),
    ])
