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
"""
import os
from typing import Dict, Iterable, List, Sequence, Tuple

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

Polygon = Sequence[Tuple[float, float]]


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
        with open(layout_file) as f:
            b = yaml.safe_load(f)['boundary']
        self.res = float(cfg.get('resolution', 0.1))
        self.origin = (b['x_min'], b['y_min'])
        self.width = int(round((b['x_max'] - b['x_min']) / self.res))
        self.height = int(round((b['y_max'] - b['y_min']) / self.res))
        self.zones: Dict[str, List] = {k: v['polygon'] for k, v in cfg['zones'].items()}
        self.closed = {k for k, v in cfg['zones'].items() if v.get('closed', False)}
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

    def _publish(self):
        grid = rasterize([self.zones[z] for z in sorted(self.closed)], self.origin,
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
