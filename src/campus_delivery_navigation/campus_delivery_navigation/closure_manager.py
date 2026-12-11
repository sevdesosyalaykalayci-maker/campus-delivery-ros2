"""
closure_manager: temporarily closed paths -> Nav2 keepout mask (item 5).

    /fleet/blocked_paths (std_msgs/String)  "close:<id>" | "open:<id>" | "<id>" (= close)
        -> [closure_manager] -> /keepout_filter_mask (OccupancyGrid, "map", transient local)
        -> costmap_filter_info_server (/costmap_filter_info) -> KeepoutFilter in every
           robot's global costmap -> planners route around the closed zones
    /fleet/closed_paths (std_msgs/String, transient local): "id1,id2" currently closed

Zones: config/closures.yaml.  Mask extent: campus_layout.yaml boundary.
A robot whose path crosses a newly closed zone gets a new path at the next replanning
(default behaviour tree: 1 Hz); if no path exists the goal fails after recoveries.

Physical barriers (``mode``, default "both"):
    keepout   only the keepout mask: the fleet is TOLD about the closure (old behaviour)
    physical  only construction fences in Gazebo: robots must SEE them with the LiDAR and
              replan from their costmaps (Nav2 obstacle layer), like a real blocked path
    both      fences + mask
Fences are spawned once through /world/<world>/create and hidden / shown with
/world/<world>/set_pose (moved under the ground when the path opens).  A fence is not
placed while a robot (TF) or a pedestrian (/pedestrians/poses) is within ``barrier_clearance``
of it, so nothing gets trapped inside a box; it is retried every second.
Barrier lines per zone: ``barriers: [[x1, y1, x2, y2], ...]`` in closures.yaml; default =
the zone's polygon outline.
"""
import math
import os
from typing import Dict, Iterable, List, Sequence, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from std_msgs.msg import String
import tf2_ros
import yaml

Polygon = Sequence[Tuple[float, float]]
Segment = Tuple[float, float, float, float]
MODES = ('keepout', 'physical', 'both')
HIDDEN_Z = -5.0
BARRIER_SDF = """<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static>
  <link name="fence">
    <collision name="c"><pose>0 0 0.5 0 0 0</pose>
      <geometry><box><size>{length:.3f} 0.15 1.0</size></box></geometry></collision>
    <visual name="v"><pose>0 0 0.5 0 0 0</pose>
      <geometry><box><size>{length:.3f} 0.15 1.0</size></box></geometry>
      <material><ambient>1 0.45 0 1</ambient><diffuse>1 0.45 0 1</diffuse></material></visual>
    <visual name="stripe"><pose>0 0 0.75 0 0 0</pose>
      <geometry><box><size>{length:.3f} 0.16 0.15</size></box></geometry>
      <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>
  </link></model></sdf>"""


def points_in_polygon(px: np.ndarray, py: np.ndarray, poly: Polygon) -> np.ndarray:
    """Even-odd ray casting for arrays of points."""
    inside = np.zeros(px.shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if y1 == y2:
            continue
        cross = (py >= min(y1, y2)) & (py < max(y1, y2))
        xint = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cross & (px < xint)
    return inside


def rasterize(polygons: Iterable[Polygon], origin: Tuple[float, float], width: int,
              height: int, resolution: float, values: Iterable[int] = ()) -> np.ndarray:
    """
    int8 grid (height, width) sampled at cell centres: 0 outside every polygon.

    Inside a polygon the cell gets its entry of ``values`` (default 100); where polygons
    overlap the LOWEST value wins (the stricter speed limit).
    """
    xs = origin[0] + (np.arange(width) + 0.5) * resolution
    ys = origin[1] + (np.arange(height) + 0.5) * resolution
    px, py = np.meshgrid(xs, ys)
    grid = np.zeros((height, width), dtype=np.int8)
    polygons, values = list(polygons), list(values)
    values += [100] * (len(polygons) - len(values))
    for poly, value in zip(polygons, values):
        inside = points_in_polygon(px, py, poly)
        free = inside & (grid == 0)
        grid[free] = value
        grid[inside] = np.minimum(grid[inside], value)
    return grid


def outline(poly: Polygon) -> List[Segment]:
    """Polygon edges as fence segments."""
    n = len(poly)
    return [(poly[i][0], poly[i][1], poly[(i + 1) % n][0], poly[(i + 1) % n][1])
            for i in range(n)]


def barrier_segments(zone: dict) -> List[Segment]:
    """Fence segments of a closures.yaml zone (explicit ``barriers`` or the outline)."""
    if 'barriers' in zone:
        return [tuple(map(float, b)) for b in zone['barriers']]
    return outline(zone['polygon'])


def segment_pose(seg: Segment) -> Tuple[float, float, float, float]:
    """(centre x, centre y, yaw, length) of a fence segment."""
    x1, y1, x2, y2 = seg
    return ((x1 + x2) / 2, (y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1),
            math.hypot(x2 - x1, y2 - y1))


def point_segment_distance(px: float, py: float, seg: Segment) -> float:
    x1, y1, x2, y2 = seg
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def parse_command(text: str, known: Iterable[str]) -> Tuple[str, str]:
    """'close:x' / 'open:x' / 'x' -> (action, id). Raises ValueError for unknown ids."""
    text = text.strip()
    action, _, zone = text.partition(':') if ':' in text else ('close', '', text)
    action = action.strip().lower()
    zone = zone.strip()
    if action not in ('close', 'open'):
        raise ValueError(f'unknown action "{action}" (use close:<id> or open:<id>)')
    if zone not in known:
        raise ValueError(f'unknown path id "{zone}" (known: {", ".join(sorted(known))})')
    return action, zone


class ClosureManager(Node):

    def __init__(self):
        super().__init__('closure_manager')
        nav = get_package_share_directory('campus_delivery_navigation')
        gz = get_package_share_directory('campus_delivery_gazebo')
        cfg_file = self.declare_parameter(
            'closures_file', os.path.join(nav, 'config', 'closures.yaml')).value
        layout_file = self.declare_parameter(
            'layout_file', os.path.join(gz, 'config', 'campus_layout.yaml')).value
        with open(cfg_file) as f:
            cfg = yaml.safe_load(f)
        self.mode = self.declare_parameter('mode', 'both').value
        if self.mode not in MODES:
            self.get_logger().error(f'mode "{self.mode}" unknown, using "both"')
            self.mode = 'both'
        world = self.declare_parameter('world', 'south_campus').value
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        self.barrier_clearance = float(
            self.declare_parameter('barrier_clearance', 1.0).value)
        with open(layout_file) as f:
            b = yaml.safe_load(f)['boundary']
        self.res = float(cfg.get('resolution', 0.1))
        self.origin = (b['x_min'], b['y_min'])
        self.width = int(round((b['x_max'] - b['x_min']) / self.res))
        self.height = int(round((b['y_max'] - b['y_min']) / self.res))
        self.zones: Dict[str, List] = {k: v['polygon'] for k, v in cfg['zones'].items()}
        self.closed = {k for k, v in cfg['zones'].items() if v.get('closed', False)}
        self.barriers: Dict[str, List[Segment]] = {
            k: barrier_segments(v) for k, v in cfg['zones'].items()}
        self.fence_state: Dict[str, str] = {}     # model name -> 'shown' | 'hidden'
        self.pedestrians: List[Tuple[float, float]] = []
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.spawn_cli = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.pose_cli = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_subscription(PoseArray, '/pedestrians/poses', self._on_peds, 10)
        if self.mode != 'keepout':
            self.create_timer(1.0, self._sync_barriers)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/keepout_filter_mask', latched)
        self.state_pub = self.create_publisher(String, '/fleet/closed_paths', latched)
        self.create_subscription(String, '/fleet/blocked_paths', self._on_cmd, 10)
        self._publish()

    def _on_cmd(self, msg: String):
        try:
            action, zone = parse_command(msg.data, self.zones)
        except ValueError as e:
            self.get_logger().error(str(e))
            return
        (self.closed.add if action == 'close' else self.closed.discard)(zone)
        self.get_logger().info(f'{action} {zone} -> closed: {sorted(self.closed) or "none"}')
        self._publish()
        if self.mode != 'keepout':
            self._sync_barriers()

    # ---- physical barriers ------------------------------------------------------------
    def _on_peds(self, msg: PoseArray):
        self.pedestrians = [(p.position.x, p.position.y) for p in msg.poses]

    def _obstructers(self) -> List[Tuple[float, float]]:
        pts = list(self.pedestrians)
        for r in self.robots:
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
                pts.append((t.transform.translation.x, t.transform.translation.y))
            except tf2_ros.TransformException:
                pass
        return pts

    def _sync_barriers(self):
        """Show the fences of closed zones, hide the others (idempotent, retried at 1 Hz)."""
        if not (self.spawn_cli.service_is_ready() and self.pose_cli.service_is_ready()):
            self.get_logger().info('waiting for Gazebo create/set_pose services (barriers)...',
                                   throttle_duration_sec=10.0)
            return
        movers = self._obstructers()
        for zone, segs in self.barriers.items():
            want = 'shown' if zone in self.closed else 'hidden'
            for i, seg in enumerate(segs):
                name = f'barrier_{zone}_{i}'
                state = self.fence_state.get(name)
                if state == want or (state is None and want == 'hidden'):
                    continue
                if want == 'shown' and any(point_segment_distance(x, y, seg)
                                           < self.barrier_clearance for x, y in movers):
                    self.get_logger().info(f'{name}: something is in the way, retrying',
                                           throttle_duration_sec=5.0)
                    continue
                x, y, yaw, length = segment_pose(seg)
                pose = Pose()
                pose.position.x, pose.position.y = x, y
                pose.position.z = 0.0 if want == 'shown' else HIDDEN_Z
                pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                if state is None:
                    req = SpawnEntity.Request()
                    req.entity_factory.name = name
                    req.entity_factory.allow_renaming = False
                    req.entity_factory.sdf = BARRIER_SDF.format(name=name, length=length)
                    req.entity_factory.pose = pose
                    future = self.spawn_cli.call_async(req)
                    # already in Gazebo (closure_manager restarted): just move it
                    future.add_done_callback(
                        lambda f, n=name, p=pose: None if f.result() is not None
                        and f.result().success else self._set_pose(n, p))
                else:
                    self._set_pose(name, pose)
                self.fence_state[name] = want

    def _set_pose(self, name: str, pose: Pose):
        req = SetEntityPose.Request()
        req.entity = Entity(name=name, type=Entity.MODEL)
        req.pose = pose
        self.pose_cli.call_async(req)

    def _publish(self):
        masked = sorted(self.closed) if self.mode != 'physical' else []
        grid = rasterize([self.zones[z] for z in masked], self.origin,
                         self.width, self.height, self.res)
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        m.info.width, m.info.height = self.width, self.height
        m.info.origin.position.x, m.info.origin.position.y = self.origin
        m.info.origin.orientation.w = 1.0
        m.data = grid.ravel().tolist()
        self.mask_pub.publish(m)
        self.state_pub.publish(String(data=','.join(sorted(self.closed))))


def main():
    rclpy.init()
    node = ClosureManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
