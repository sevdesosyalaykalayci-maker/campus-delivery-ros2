"""
Start Gazebo with the South Campus world and spawn both robots.

ros2 launch campus_delivery_gazebo sim.launch.py            # with GUI
ros2 launch campus_delivery_gazebo sim.launch.py gui:=false # headless server only
ros2 launch campus_delivery_gazebo sim.launch.py use_nvidia:=true  # hybrid laptop: NVIDIA GPU
ros2 launch campus_delivery_gazebo sim.launch.py start:=station    # robots beside the station

Also starts campus_markers.py (RViz markers of the places, narrow passages, robots,
pedestrians and plans); markers:=false leaves it out.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

ROBOTS = ('heavy', 'agile')


def _setup(context):
    pkg = get_package_share_directory('campus_delivery_gazebo')
    desc_pkg = get_package_share_directory('campus_delivery_description')
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    start = LaunchConfiguration('start').perform(context)
    odom_tf = LaunchConfiguration('odom_tf').perform(context).lower() == 'true'
    with open(os.path.join(pkg, 'config', 'campus_layout.yaml')) as f:
        layout = yaml.safe_load(f)

    gz_args = f'-r {world}' if gui else f'-r -s --headless-rendering {world}'
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge_common.yaml')}],
             output='screen'),
    ]

    if LaunchConfiguration('markers').perform(context).lower() == 'true':
        actions.append(Node(package='campus_delivery_gazebo', executable='campus_markers.py',
                            name='campus_markers', parameters=[{'use_sim_time': True}],
                            output='screen'))

    for robot in ROBOTS:
        spec = layout['robots'][robot]
        x, y, yaw = spec['spawn'] if start == 'spawn' else spec['starts'][start]
        actions += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    desc_pkg, 'launch', 'robot_state_publisher.launch.py')),
                launch_arguments={'robot': robot, 'use_sim_time': 'true'}.items()),
            Node(package='ros_gz_sim', executable='create', name=f'spawn_{robot}',
                 arguments=['-name', robot, '-topic', f'/{robot}/robot_description',
                            '-x', str(x), '-y', str(y), '-z', '0.05', '-Y', str(yaw)],
                 output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'{robot}_bridge',
                 parameters=[{'config_file': os.path.join(pkg, 'config', f'bridge_{robot}.yaml'),
                              'use_sim_time': True}],
                 output='screen'),
        ]
        if odom_tf:
            actions.append(Node(
                package='ros_gz_bridge', executable='parameter_bridge', name=f'{robot}_odom_tf',
                parameters=[{'config_file': os.path.join(
                    pkg, 'config', f'bridge_{robot}_odom_tf.yaml'), 'use_sim_time': True}],
                output='screen'))
    return actions


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory('campus_delivery_gazebo'), 'worlds', 'south_campus.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_nvidia', default_value='false',
                              description='render Gazebo on the NVIDIA GPU of a hybrid laptop '
                                          '(PRIME render offload)'),
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1',
                               condition=IfCondition(LaunchConfiguration('use_nvidia'))),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia',
                               condition=IfCondition(LaunchConfiguration('use_nvidia'))),
        DeclareLaunchArgument('odom_tf', default_value='true',
                              description='publish wheel-odometry TF from Gazebo '
                                          '(false when the EKF runs)'),
        DeclareLaunchArgument('start', default_value='spawn',
                              description='start poses: spawn (depot) or a name in '
                                          'campus_layout.yaml robots.<robot>.starts'),
        DeclareLaunchArgument('markers', default_value='true',
                              description='RViz markers: places, narrow passages, robot '
                                          'labels, pedestrians, plans (campus_markers.py)'),
        OpaqueFunction(function=_setup),
    ])
