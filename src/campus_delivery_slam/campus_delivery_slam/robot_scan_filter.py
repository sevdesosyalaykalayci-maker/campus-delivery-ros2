"""
robot_scan_filter: remove the OTHER robots from a robot's laser scan before SLAM.

Without this, each robot's SLAM writes the other robot's body into its map as a static
obstacle (a "ghost" that stays after the robot has left).  Navigation costmaps still use
the raw /<ns>/scan, because the other robot is a real (dynamic) obstacle.

    /<ns>/scan  ->  [robot_scan_filter]  ->  /<ns>/scan_filtered  ->  slam_toolbox

ROS parameters: robot (own namespace), others (namespaces of the other robots),
footprints (flat list [length, width] per entry of ``others``, body + margin).
"""
import math
from typing import Sequence, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros

Box = Tuple[float, float, float, float, float]   # cx, cy, yaw, length, width (sensor frame)


def mask_boxes(ranges: np.ndarray, angle_min: float, angle_increment: float,
               boxes: Sequence[Box]) -> np.ndarray:
    """Return a boolean mask of rays whose end point lies inside any of ``boxes``."""
    angles = angle_min + angle_increment * np.arange(len(ranges))
    finite = np.isfinite(ranges)
    r = np.where(finite, ranges, 0.0)
    px, py = r * np.cos(angles), r * np.sin(angles)
    hit = np.zeros(len(ranges), dtype=bool)
    for cx, cy, yaw, length, width in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = px - cx, py - cy
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        hit |= finite & (np.abs(lx) <= length / 2) & (np.abs(ly) <= width / 2)
    return hit


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotScanFilter(Node):

    def __init__(self):
        super().__init__('robot_scan_filter')
        self.robot = self.declare_parameter('robot', 'heavy').value
        self.others = list(self.declare_parameter('others', ['agile']).value)
        fp = list(self.declare_parameter('footprints', [0.62, 0.52]).value)
        self.footprint = {o: (fp[2 * i], fp[2 * i + 1]) for i, o in enumerate(self.others)}
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(
            LaserScan, f'/{self.robot}/scan_filtered', qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, f'/{self.robot}/scan', self._on_scan, qos_profile_sensor_data)
        self.removed = 0

    def _pose2d(self, target: str, source: str):
        t = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
        p = t.transform.translation
        return p.x, p.y, _yaw(t.transform.rotation)

    def _in_map(self, ns: str, frame: str):
        """
        Pose of ``frame`` (a frame of robot ``ns``) in ``map``.

        Normally map -> <ns>/map -> <ns>/odom -> frame. Before that robot's SLAM has
        published <ns>/map -> <ns>/odom (first seconds), <ns>/odom is taken equal to
        <ns>/map, which is exact at start-up because both begin at the spawn pose.
        """
        try:
            return self._pose2d('map', frame)
        except tf2_ros.TransformException:
            return _compose(self._pose2d('map', f'{ns}/map'), self._pose2d(f'{ns}/odom', frame))

    def _on_scan(self, msg: LaserScan):
        boxes = []
        try:
            sensor = self._in_map(self.robot, msg.header.frame_id)
            for o in self.others:
                other = self._in_map(o, f'{o}/base_footprint')
                boxes.append((*_relative(sensor, other), *self.footprint[o]))
        except tf2_ros.TransformException:
            # never pass an unfiltered scan to SLAM: the other robot would be mapped
            return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        hit = mask_boxes(ranges, msg.angle_min, msg.angle_increment, boxes)
        if hit.any():
            ranges[hit] = np.inf
            msg.ranges = ranges.tolist()
            self.removed += int(hit.sum())
        self.pub.publish(msg)


def _compose(a, b):
    """Return pose a * b for 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def _relative(a, b):
    """Return pose of b expressed in frame a (inverse(a) * b)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]


def main():
    rclpy.init()
    node = RobotScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
