"""
map_merger: /heavy/map + /agile/map -> /map, using the known spawn poses.

ROS parameters: layout_file (campus_layout.yaml with spawn poses and the campus boundary,
default from campus_delivery_gazebo), robots (namespaces to merge), resolution [m],
margin [m] around the boundary, publish_period [s], global_frame (default "map") and
clear_robot_footprints (default false) and robot_footprints (flat list [length, width] per
robot): if enabled, every cell a robot's body has covered is forced FREE. Normally not needed
because robot_scan_filter already removes the other robots from the SLAM scans; it is also
unsafe after a collision (a robot pressed against a wall would erase part of the wall).
"""
import array
import os

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import tf2_ros
import yaml

from .grid_merge import GridMerger, GridSpec, SourceMap


def _yaw_from_quat(q):
    import math
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MapMerger(Node):

    def __init__(self):
        super().__init__('map_merger')
        layout_file = self.declare_parameter('layout_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_gazebo'), 'config', 'campus_layout.yaml')
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        res = float(self.declare_parameter('resolution', 0.05).value)
        margin = float(self.declare_parameter('margin', 1.0).value)
        period = float(self.declare_parameter('publish_period', 1.0).value)
        self.frame = self.declare_parameter('global_frame', 'map').value
        self.clear_footprints = bool(self.declare_parameter('clear_robot_footprints', False).value)
        fp = list(self.declare_parameter('robot_footprints', [1.0, 0.75, 0.42, 0.32]).value)
        self.footprint = {r: (fp[2 * i], fp[2 * i + 1]) for i, r in enumerate(self.robots)}

        with open(layout_file) as f:
            layout = yaml.safe_load(f)
        b = layout['boundary']
        self.spec = GridSpec(
            resolution=res,
            width=int(round((b['x_max'] - b['x_min'] + 2 * margin) / res)),
            height=int(round((b['y_max'] - b['y_min'] + 2 * margin) / res)),
            origin_x=b['x_min'] - margin, origin_y=b['y_min'] - margin)
        self.spawn = {r: tuple(layout['robots'][r]['spawn']) for r in self.robots}
        self.merger = GridMerger(self.spec)
        self.swept = np.zeros((self.spec.height, self.spec.width), dtype=bool)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if self.clear_footprints:
            self.create_timer(0.2, self._track_robots)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.maps = {r: None for r in self.robots}
        self.dirty = True
        for r in self.robots:
            self.create_subscription(OccupancyGrid, f'/{r}/map',
                                     lambda m, r=r: self._on_map(r, m), latched)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            f'merging {["/%s/map" % r for r in self.robots]} -> /map '
            f'({self.spec.width}x{self.spec.height} @ {res} m)')

    def _on_map(self, robot, msg: OccupancyGrid):
        info = msg.info
        spec = GridSpec(info.resolution, info.width, info.height,
                        info.origin.position.x, info.origin.position.y,
                        _yaw_from_quat(info.origin.orientation))
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.maps[robot] = SourceMap(spec, data, self.spawn[robot])
        self.dirty = True

    def _track_robots(self):
        for r in self.robots:
            try:
                t = self.tf_buffer.lookup_transform(
                    self.frame, f'{r}/base_footprint', rclpy.time.Time())
            except tf2_ros.TransformException:
                continue
            p, q = t.transform.translation, t.transform.rotation
            length, width = self.footprint[r]
            self.merger.mark_box(self.swept, p.x, p.y, _yaw_from_quat(q), length, width)
            self.dirty = True

    def _tick(self):
        if not self.dirty:
            return
        self.dirty = False
        merged = self.merger.merge(list(self.maps.values()), force_free=self.swept)
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.spec.resolution
        msg.info.width = self.spec.width
        msg.info.height = self.spec.height
        msg.info.origin.position.x = self.spec.origin_x
        msg.info.origin.position.y = self.spec.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array('b', merged.tobytes())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MapMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
