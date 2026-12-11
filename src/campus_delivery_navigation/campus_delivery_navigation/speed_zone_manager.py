"""
speed_zone_manager: slow zones -> Nav2 speed filter mask.

    config/speed_zones.yaml (+ /fleet/speed_zones "enable:<id>" | "disable:<id>")
        -> [speed_zone_manager] -> /speed_filter_mask (OccupancyGrid, "map", transient local,
           cell = max speed in % of max_vel_x, 0 = no limit)
        -> costmap_filter_info_server (/speed_filter_info, type 1 = percent)
        -> SpeedFilter in every robot's global costmap -> /<ns>/speed_limit
        -> controller_server (RPP) caps its speed
    /fleet/active_speed_zones (std_msgs/String, transient local): "id1,id2"

Mask extent: campus_layout.yaml boundary (same as closure_manager).
"""
import os
from typing import Tuple

from ament_index_python.packages import get_package_share_directory
from campus_delivery_navigation.closure_manager import rasterize
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml


def parse_zone_command(text: str, known) -> Tuple[str, str]:
    """'enable:x' / 'disable:x' -> (action, id). Raises ValueError otherwise."""
    action, sep, zone = text.strip().partition(':')
    action, zone = action.strip().lower(), zone.strip()
    if not sep or action not in ('enable', 'disable'):
        raise ValueError(f'bad command "{text}" (use enable:<id> or disable:<id>)')
    if zone not in known:
        raise ValueError(f'unknown speed zone "{zone}" (known: {", ".join(sorted(known))})')
    return action, zone


class SpeedZoneManager(Node):

    def __init__(self):
        super().__init__('speed_zone_manager')
        nav = get_package_share_directory('campus_delivery_navigation')
        gz = get_package_share_directory('campus_delivery_gazebo')
        cfg_file = self.declare_parameter(
            'zones_file', os.path.join(nav, 'config', 'speed_zones.yaml')).value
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
        self.zones = cfg['zones']
        for name, z in self.zones.items():
            if not 1 <= int(z['percent']) <= 99:
                raise ValueError(f'speed zone {name}: percent must be 1..99')
        self.active = {k for k, v in self.zones.items() if v.get('enabled', True)}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/speed_filter_mask', latched)
        self.state_pub = self.create_publisher(String, '/fleet/active_speed_zones', latched)
        self.create_subscription(String, '/fleet/speed_zones', self._on_cmd, 10)
        self._publish()

    def _on_cmd(self, msg: String):
        try:
            action, zone = parse_zone_command(msg.data, self.zones)
        except ValueError as e:
            self.get_logger().error(str(e))
            return
        (self.active.add if action == 'enable' else self.active.discard)(zone)
        self.get_logger().info(f'{action} {zone} -> active: {sorted(self.active) or "none"}')
        self._publish()

    def _publish(self):
        names = sorted(self.active)
        grid = rasterize([self.zones[z]['polygon'] for z in names], self.origin, self.width,
                         self.height, self.res, [int(self.zones[z]['percent']) for z in names])
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        m.info.width, m.info.height = self.width, self.height
        m.info.origin.position.x, m.info.origin.position.y = self.origin
        m.info.origin.orientation.w = 1.0
        m.data = grid.ravel().tolist()
        self.mask_pub.publish(m)
        self.state_pub.publish(String(data=','.join(names)))


def main():
    rclpy.init()
    node = SpeedZoneManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
