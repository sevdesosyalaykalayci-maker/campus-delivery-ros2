"""
pedestrian_sim: walking students as moving obstacles in Gazebo (item 4, test tool).

Spawns one cylinder per entry of config/pedestrians.yaml through the Gazebo services
(bridged by pedestrians.launch.py) and moves it back and forth along its waypoints with
/world/<world>/set_pose at ``rate`` Hz.  Navigation sees them only through the LiDARs,
exactly like real people; nothing in Nav2 knows about this node.

Two kinds of pedestrians (``attentive`` per entry in the YAML, default true):
* attentive: notices robots and waits while one is closer than ``stop_distance`` to the
  point ``look_ahead`` m in front of them,
* inattentive (looking at the phone): walks on without noticing the robot; avoiding them is
  the robot's job.  They only stop when the next step would put their body inside a robot
  (the models are teleported, so without this they would walk THROUGH it).  Such a contact
  is a collision in nav_metrics.

Outputs: /pedestrians/poses (geometry_msgs/PoseArray, frame "map") for metrics and RViz.
Will be replaced by Task 1's <actor> pedestrians; keep the topic so nav_metrics works.
"""
import math
import os
from typing import Sequence, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
import tf2_ros
import yaml

SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static>
  <link name="body"><pose>0 0 {hz} 0 0 0</pose>
    <collision name="c"><geometry><cylinder><radius>{r}</radius><length>{h}</length>
      </cylinder></geometry></collision>
    <visual name="v"><geometry><cylinder><radius>{r}</radius><length>{h}</length>
      </cylinder></geometry>
      <material><ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material>
    </visual></link></model></sdf>"""


def walk(waypoints: Sequence[Tuple[float, float]], speed: float,
         t: float) -> Tuple[float, float, float]:
    """(x, y, yaw) at time t when walking the polyline there and back, forever."""
    return walk_at(waypoints, speed * t)


def walk_at(waypoints: Sequence[Tuple[float, float]], s: float) -> Tuple[float, float, float]:
    """(x, y, yaw) after walking ``s`` metres along the polyline there and back."""
    pts = np.asarray(waypoints, dtype=float)
    if len(pts) == 1:
        return pts[0][0], pts[0][1], 0.0
    route = np.vstack([pts, pts[-2::-1]])                     # there and back
    seg = np.hypot(*np.diff(route, axis=0).T)
    total = seg.sum()
    s = s % total
    i = int(np.searchsorted(np.cumsum(seg), s, side='right'))
    i = min(i, len(seg) - 1)
    a, b = route[i], route[i + 1]
    f = (s - (np.cumsum(seg)[i] - seg[i])) / seg[i]
    p = a + f * (b - a)
    return float(p[0]), float(p[1]), math.atan2(b[1] - a[1], b[0] - a[0])


RobotBox = Tuple[float, float, float, float, float]   # x, y, yaw, length, width ("map")


def may_step(nxt: Tuple[float, float], ahead: Tuple[float, float], attentive: bool,
             robots: Sequence[RobotBox], radius: float, stop_distance: float) -> bool:
    """Whether a pedestrian may move to ``nxt`` (``ahead``: point it is looking at)."""
    for rx, ry, ryaw, length, width in robots:
        if attentive and math.hypot(ahead[0] - rx, ahead[1] - ry) < stop_distance:
            return False
        c, s = math.cos(ryaw), math.sin(ryaw)
        dx, dy = nxt[0] - rx, nxt[1] - ry
        lx, ly = abs(c * dx + s * dy), abs(-s * dx + c * dy)
        gap = math.hypot(max(lx - length / 2, 0.0), max(ly - width / 2, 0.0))
        if gap < radius:
            return False      # would step into the robot's body
    return True


class PedestrianSim(Node):

    def __init__(self):
        super().__init__('pedestrian_sim')
        share = get_package_share_directory('campus_delivery_navigation')
        cfg_file = self.declare_parameter(
            'config', os.path.join(share, 'config', 'pedestrians.yaml')).value
        world = self.declare_parameter('world', 'south_campus').value
        rate = float(self.declare_parameter('rate', 10.0).value)
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        self.stop_distance = float(self.declare_parameter('stop_distance', 1.2).value)
        self.look_ahead = float(self.declare_parameter('look_ahead', 0.8).value)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        with open(os.path.join(share, 'config', 'robots.yaml')) as f:
            robot_values = yaml.safe_load(f)
        self.body = {r: tuple(robot_values[r]['body']) for r in self.robots}
        with open(cfg_file) as f:
            cfg = yaml.safe_load(f)
        self.r, self.h = float(cfg['radius']), float(cfg['height'])
        self.peds = cfg['pedestrians']
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.pub = self.create_publisher(PoseArray, '/pedestrians/poses', 10)
        self.spawned = False
        self.last = None
        self.s = {name: 0.0 for name in self.peds}
        self.create_timer(1.0 / rate, self._tick)

    def _spawn_all(self):
        if not (self.spawn_cli.service_is_ready() and self.pose_cli.service_is_ready()):
            self.get_logger().info('waiting for Gazebo create/set_pose services...',
                                   throttle_duration_sec=5.0)
            return False
        for name, p in self.peds.items():
            x, y, _ = walk(p['waypoints'], p['speed'], 0.0)
            req = SpawnEntity.Request()
            req.entity_factory.name = name
            req.entity_factory.allow_renaming = False
            req.entity_factory.sdf = SDF.format(name=name, r=self.r, h=self.h, hz=self.h / 2)
            req.entity_factory.pose.position.x, req.entity_factory.pose.position.y = x, y
            self.spawn_cli.call_async(req)
        self.get_logger().info(f'spawned {len(self.peds)} pedestrians')
        return True

    def _tick(self):
        if not self.spawned:
            self.spawned = self._spawn_all()
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0 if self.last is None else max(0.0, now - self.last)
        self.last = now
        robots = []
        for r in self.robots:
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
            except tf2_ros.TransformException:
                continue
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            robots.append((t.transform.translation.x, t.transform.translation.y, yaw,
                           *self.body[r]))
        out = PoseArray()
        out.header.frame_id = 'map'
        out.header.stamp = self.get_clock().now().to_msg()
        for name, p in self.peds.items():
            x, y, yaw = walk_at(p['waypoints'], self.s[name])
            s_next = self.s[name] + p['speed'] * dt
            nx, ny, _ = walk_at(p['waypoints'], s_next)
            ahead = (x + self.look_ahead * math.cos(yaw), y + self.look_ahead * math.sin(yaw))
            if may_step((nx, ny), ahead, p.get('attentive', True), robots, self.r,
                        self.stop_distance):
                self.s[name] = s_next
                x, y, yaw = walk_at(p['waypoints'], s_next)
            pose = Pose()
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            out.poses.append(pose)
            req = SetEntityPose.Request()
            req.entity = Entity(name=name, type=Entity.MODEL)
            req.pose = pose
            self.pose_cli.call_async(req)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = PedestrianSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
