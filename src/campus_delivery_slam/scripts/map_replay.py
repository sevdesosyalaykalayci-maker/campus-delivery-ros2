#!/usr/bin/env python3
"""
Publish saved robot maps on /<ns>/map at a fixed rate, standing in for slam_toolbox (Görev 2, H5).

    python3 map_replay.py <maps folder> heavy,agile [rate_hz]

Each map is published in its own frame <ns>/map, exactly as slam_toolbox publishes it, so a
map merger can be run and compared offline on the same input.
"""
import array
import sys

from campus_delivery_slam.map_metrics import load_map
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapReplay(Node):

    def __init__(self, folder, robots, rate):
        super().__init__('map_replay')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.items = []
        for ns in robots:
            grid, info = load_map(f'{folder}/{ns}.yaml', pad=0.0)
            m = OccupancyGrid()
            m.header.frame_id = f'{ns}/map'
            m.info.resolution = info.resolution
            m.info.height, m.info.width = grid.shape
            m.info.origin.position.x, m.info.origin.position.y = info.origin
            m.info.origin.orientation.w = 1.0
            m.data = array.array('b', grid.tobytes())
            self.items.append((self.create_publisher(OccupancyGrid, f'/{ns}/map', qos), m))
        self.create_timer(1.0 / rate, self.tick)
        self.tick()

    def tick(self):
        now = self.get_clock().now().to_msg()
        for pub, m in self.items:
            m.header.stamp = now
            pub.publish(m)


def main():
    rclpy.init()
    rate = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    rclpy.spin(MapReplay(sys.argv[1], sys.argv[2].split(','), rate))


if __name__ == '__main__':
    main()
