"""
Publish one robot's description inside its own namespace.

ros2 launch campus_delivery_description robot_state_publisher.launch.py robot:=heavy
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context) or robot
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('campus_delivery_description'), 'urdf', f'{robot}.urdf.xacro'])
    description = ParameterValue(
        Command(['xacro ', xacro_file, f' namespace:={namespace}']), value_type=str)
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        # one shared TF tree (/tf, /tf_static); every frame is prefixed with "<ns>/"
        parameters=[{'robot_description': description,
                     'frame_prefix': f'{namespace}/',
                     'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='heavy', description='heavy | agile'),
        DeclareLaunchArgument('namespace', default_value='', description='defaults to robot'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
