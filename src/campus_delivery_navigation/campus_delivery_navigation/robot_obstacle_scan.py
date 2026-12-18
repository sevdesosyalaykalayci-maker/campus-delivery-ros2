"""
robot_obstacle_scan: let every robot "see" the other robots in its costmaps.

Problem: heavy's 2D LiDAR is at 0.51 m and agile's (Jackal) body is lower, so heavy's scan
never hits agile and heavy can drive into it.  Solution: both robots already share one TF
tree, so we know where every robot is.  For each robot <ns> this node publishes a
*virtual* laser scan ``/<ns>/robots_scan`` (frame ``<ns>/base_footprint``) whose rays stop
at the bodies of the OTHER robots and are ``inf`` everywhere else.

nav2_template.yaml feeds it to a separate ObstacleLayer ("robots_layer") with
``inf_is_valid: true``: every update clears the whole circle (old positions of the other
robot disappear) and marks where the other robots are now.  Because the layer has its
own grid, this clearing never erases real obstacles seen by the LiDAR layer.

    TF (map -> <other>/base_footprint)  ->  /<ns>/robots_scan  ->  robots_layer

ROS parameters: robots (all robot namespaces), bodies (flat [length, width] per robot),
rate (Hz), range_max (m), num_rays, margin (m added to each side of a body),
max_tf_age (s: a robot whose TF is older than this is ignored).

Robustness (known issue 13, 2026-12-12: once the node was alive but published nothing and
collision_monitor stopped both robots with "invalid source"):
- the timer runs on the steady (wall) clock, so it fires even if /clock starts late or
  jumps; the messages still carry ROS (sim) time stamps;
- every robot gets a scan on every tick, also while its own TF is missing (then all rays
  are inf = "no other robot", stamped with the current ROS time);
- a missing TF is logged (throttled) instead of silently skipping the robot.
"""
import math
from typing import Sequence, Tuple

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros

Pose2D = Tuple[float, float, float]
Box = Tuple[float, float, float, float, float]   # cx, cy, yaw, length, width (scan frame)


def ray_box_ranges(angles: np.ndarray, boxes: Sequence[Box],
                   range_max: float) -> np.ndarray:
    """
    Distance along each ray (from the origin) to the first box it hits, ``inf`` if none.

    Slab method in each box's own frame.  A box that contains the origin is ignored
    (that would be the robot itself, or a pose error; marking it would block the robot).
    """
    ranges = np.full(len(angles), np.inf)
    dx_all, dy_all = np.cos(angles), np.sin(angles)
    for cx, cy, yaw, length, width in boxes:
        c, s = math.cos(yaw), math.sin(yaw)
        # origin and ray directions in the box frame
        ox, oy = -(c * cx + s * cy), -(-s * cx + c * cy)
        hx, hy = length / 2.0, width / 2.0
        if abs(ox) <= hx and abs(oy) <= hy:
            continue
        dx, dy = c * dx_all + s * dy_all, -s * dx_all + c * dy_all
        with np.errstate(divide='ignore', invalid='ignore'):
            tx1, tx2 = (-hx - ox) / dx, (hx - ox) / dx
            ty1, ty2 = (-hy - oy) / dy, (hy - oy) / dy
        # rays parallel to a slab: inside the slab -> (-inf, inf), outside -> no hit
        par_x, par_y = dx == 0.0, dy == 0.0
        tx_lo = np.where(par_x, np.where(abs(ox) <= hx, -np.inf, np.inf), np.minimum(tx1, tx2))
        tx_hi = np.where(par_x, np.where(abs(ox) <= hx, np.inf, -np.inf), np.maximum(tx1, tx2))
        ty_lo = np.where(par_y, np.where(abs(oy) <= hy, -np.inf, np.inf), np.minimum(ty1, ty2))
        ty_hi = np.where(par_y, np.where(abs(oy) <= hy, np.inf, -np.inf), np.maximum(ty1, ty2))
        t_in, t_out = np.maximum(tx_lo, ty_lo), np.minimum(tx_hi, ty_hi)
        hit = (t_in <= t_out) & (t_in > 0.0) & (t_in <= range_max)
        ranges = np.where(hit, np.minimum(ranges, t_in), ranges)
    return ranges


def relative(a: Pose2D, b: Pose2D) -> Pose2D:
    """Return pose of b expressed in frame a (inverse(a) * b)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RobotObstacleScan(Node):

    def __init__(self):
        super().__init__('robot_obstacle_scan')
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        bodies = list(self.declare_parameter('bodies', [0.81, 0.85, 0.51, 0.43]).value)
        self.margin = float(self.declare_parameter('margin', 0.05).value)
        self.range_max = float(self.declare_parameter('range_max', 8.0).value)
        n = int(self.declare_parameter('num_rays', 720).value)
        self.max_tf_age = float(self.declare_parameter('max_tf_age', 1.0).value)
        rate = float(self.declare_parameter('rate', 10.0).value)
        self.body = {r: (bodies[2 * i] + 2 * self.margin, bodies[2 * i + 1] + 2 * self.margin)
                     for i, r in enumerate(self.robots)}
        self.angle_min, self.angle_inc = -math.pi, 2.0 * math.pi / n
        self.angles = self.angle_min + self.angle_inc * np.arange(n)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pubs = {r: self.create_publisher(LaserScan, f'/{r}/robots_scan',
                                              qos_profile_sensor_data)
                     for r in self.robots}
        self.create_timer(1.0 / rate, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _lookup(self, robot: str):
        """(pose in map, stamp) of <robot>/base_footprint, or None if TF is missing."""
        try:
            t = self.tf_buffer.lookup_transform('map', f'{robot}/base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        p = t.transform.translation
        return (p.x, p.y, yaw_of(t.transform.rotation)), Time.from_msg(t.header.stamp)

    def _tick(self):
        poses = {r: self._lookup(r) for r in self.robots}
        for robot in self.robots:
            boxes = []
            if poses[robot] is None:
                # no pose yet (e.g. AMCL not initialised): publish "nothing seen" so the
                # consumers keep a live source
                self.get_logger().warn(f'no TF map -> {robot}/base_footprint yet',
                                       throttle_duration_sec=10.0)
                self._publish(robot, self.get_clock().now(), boxes)
                continue
            own, stamp = poses[robot]
            for other in self.robots:
                if other == robot or poses[other] is None:
                    continue
                pose, other_stamp = poses[other]
                if abs((stamp - other_stamp).nanoseconds) * 1e-9 > self.max_tf_age:
                    continue  # stale TF: that robot is probably not running
                boxes.append((*relative(own, pose), *self.body[other]))
            self._publish(robot, stamp, boxes)

    def _publish(self, robot: str, stamp: Time, boxes):
        msg = LaserScan()
        msg.header.frame_id = f'{robot}/base_footprint'
        msg.header.stamp = stamp.to_msg()
        msg.angle_min = self.angle_min
        msg.angle_max = self.angle_min + self.angle_inc * (len(self.angles) - 1)
        msg.angle_increment = self.angle_inc
        msg.range_min = 0.0
        msg.range_max = self.range_max
        msg.ranges = ray_box_ranges(self.angles, boxes, self.range_max).astype(
            np.float32).tolist()
        self.pubs[robot].publish(msg)


def main():
    rclpy.init()
    node = RobotObstacleScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
