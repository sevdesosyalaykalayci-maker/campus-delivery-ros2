"""
gate_clearer: keep narrow gates open in the global costmaps (known issue 18).

Problem (sim 2026-12-18): after a while agile's global costmap had the whole 0.80 / 0.84 m
gate opening marked lethal by old LiDAR marks in the obstacle layer (the saved map has it
free).  Rays rarely pass straight through such a narrow, often oblique opening, so the marks
are never raytraced away; the planner then made a 48 m detour.  A full clear of the global
costmap found the 8 m path through the gate again.

So: while a robot that fits through a gate is within ``near_dist`` of one, its global costmap
is cleared (``/<ns>/global_costmap/clear_entirely_global_costmap``) at most once every
``period`` seconds.  The static map comes back at once; the LiDAR, the other robots and the
keepout / speed filters re-mark within the next costmap update (1 Hz), and the local costmap
(what the controller and collision_monitor use) is not touched.

ROS parameters: robots (namespaces to watch), layout_file (campus_layout.yaml, default from
campus_delivery_gazebo), near_dist (m, default 15), period (s, default 15).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from campus_delivery_navigation.gates import gates_from_walls
from nav2_msgs.srv import ClearEntireCostmap
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
import tf2_ros
import yaml


def near_any(point, centers, dist: float) -> bool:
    """Return True if ``point`` is within ``dist`` of one of ``centers``."""
    return any(math.dist(point, c) <= dist for c in centers)


class GateClearer(Node):

    def __init__(self):
        super().__init__('gate_clearer')
        self.robots = list(self.declare_parameter('robots', ['agile']).value)
        layout_file = self.declare_parameter('layout_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_gazebo'), 'config',
            'campus_layout.yaml')
        self.near = float(self.declare_parameter('near_dist', 15.0).value)
        self.period = float(self.declare_parameter('period', 15.0).value)
        with open(layout_file) as f:
            layout = yaml.safe_load(f)
        self.centers = [g.center for g in gates_from_walls(layout.get('walls', {}) or {})]
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.clear_clients = {r: self.create_client(
            ClearEntireCostmap, f'/{r}/global_costmap/clear_entirely_global_costmap')
            for r in self.robots}
        self.last = {r: -math.inf for r in self.robots}
        self.get_logger().info(f'watching {self.robots} near {len(self.centers)} gates')
        self.create_timer(1.0, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        for r in self.robots:
            if now - self.last[r] < self.period or not self.clear_clients[r].service_is_ready():
                continue
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
            except tf2_ros.TransformException:
                continue
            p = (t.transform.translation.x, t.transform.translation.y)
            if near_any(p, self.centers, self.near):
                self.clear_clients[r].call_async(ClearEntireCostmap.Request())
                self.last[r] = now
                self.get_logger().debug(f'[{r}] near a gate: global costmap cleared')


def main():
    rclpy.init()
    node = GateClearer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
