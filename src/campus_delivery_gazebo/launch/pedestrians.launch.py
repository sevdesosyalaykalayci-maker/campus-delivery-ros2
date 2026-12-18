"""
Walking people in the running South Campus simulation (Görev 1); start after sim.launch.py.

ros2 launch campus_delivery_gazebo pedestrians.launch.py
ros2 launch campus_delivery_gazebo pedestrians.launch.py config:=/path/to/my_peds.yaml

Each entry of the config becomes a Gazebo <actor> (models/walking_person) driven by the
PedestrianWalker system (src/pedestrian_walker.cc), spawned through the Gazebo create
service.  Their poses are bridged to /pedestrians/poses (geometry_msgs/PoseArray, frame
"map").  Default config: Görev 3's campus_delivery_navigation/config/pedestrians.yaml
(radius, pedestrians: {name: {speed, waypoints, attentive}}; its `height` was for the old
cylinders and is not used).  Actors are visual only: the LiDARs see them, physics does not.
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

ACTOR = """<?xml version="1.0"?>
<sdf version="1.9">
  <actor name="{name}">
    <skin><filename>{mesh}</filename><scale>1.0</scale></skin>
    <animation name="walking">
      <filename>{mesh}</filename><scale>1.0</scale><interpolate_x>true</interpolate_x>
    </animation>
    <plugin filename="campus_pedestrian_walker" name="campus_delivery_gazebo::PedestrianWalker">
      <waypoints>{waypoints}</waypoints>
      <speed>{speed}</speed>
      <attentive>{attentive}</attentive>
      <radius>{radius}</radius>
      <robots>{robots}</robots>
    </plugin>
  </actor>
</sdf>
"""
ROOT_HEIGHT = 1.0      # the actor's root (torso) above the ground, so its feet touch it


def actor_sdf(name, ped, radius, mesh, robots=('heavy', 'agile')):
    """SDF of one pedestrian actor (``ped``: an entry of the pedestrians config)."""
    return ACTOR.format(
        name=name, mesh=mesh, speed=float(ped['speed']), radius=float(radius),
        attentive=str(bool(ped.get('attentive', True))).lower(), robots=' '.join(robots),
        waypoints=' '.join(f'{float(x):g} {float(y):g}' for x, y in ped['waypoints']))


def default_config():
    try:
        share = get_package_share_directory('campus_delivery_navigation')
    except PackageNotFoundError:
        return ''
    return os.path.join(share, 'config', 'pedestrians.yaml')


def _setup(context):
    cfg_file = LaunchConfiguration('config').perform(context) or default_config()
    world = LaunchConfiguration('world').perform(context)
    robots = LaunchConfiguration('robots').perform(context).split()
    mesh = os.path.join(get_package_share_directory('campus_delivery_gazebo'),
                        'models', 'walking_person', 'meshes', 'walk.dae')
    with open(cfg_file) as f:
        cfg = yaml.safe_load(f)
    actions = [
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='pedestrian_pose_bridge', output='screen',
             arguments=['/pedestrians/poses@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'],
             parameters=[{'use_sim_time': True}]),
    ]
    for name, ped in cfg['pedestrians'].items():
        # only the root height: PedestrianWalker places the actor on its route
        actions.append(Node(
            package='ros_gz_sim', executable='create', name=f'spawn_{name}', output='screen',
            arguments=['-world', world, '-name', name,
                       '-string', actor_sdf(name, ped, cfg.get('radius', 0.25), mesh, robots),
                       '-z', str(ROOT_HEIGHT)]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='south_campus'),
        DeclareLaunchArgument('config', default_value='',
                              description='pedestrians YAML (default: '
                                          'campus_delivery_navigation config/pedestrians.yaml)'),
        DeclareLaunchArgument('robots', default_value='heavy agile',
                              description='models the pedestrians must not walk into'),
        OpaqueFunction(function=_setup),
    ])
