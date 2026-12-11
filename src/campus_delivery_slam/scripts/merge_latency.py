#!/usr/bin/env python3
"""
H6 / KT3 (Görev 2): map sharing delay = robot map arrives -> next merged map arrives.

    python3 merge_latency.py <merged topic> [seconds] [robot map topic]

Run next to map_replay.py (robot maps) and one merger, e.g.:
    python3 map_replay.py <maps> heavy,agile 0.5 &  ros2 run campus_delivery_slam map_merger &
    python3 merge_latency.py /map 70
End to end, a scan reaches the merged map after slam_toolbox's map_update_interval (2 s here)
plus this delay.
"""
import statistics
import sys
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    merged = sys.argv[1]
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
    robot = sys.argv[3] if len(sys.argv) > 3 else '/heavy/map'
    rclpy.init()
    node = Node('merge_latency')
    qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    pending, delays = [], []

    def on_merged(_):
        t = time.monotonic()
        while pending:
            delays.append(t - pending.pop(0))

    node.create_subscription(OccupancyGrid, robot, lambda _: pending.append(time.monotonic()), qos)
    node.create_subscription(OccupancyGrid, merged, on_merged, qos)
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.1)
    delays = delays[2:]                             # latched messages from start-up
    print(f'{merged}: n={len(delays)} mean={statistics.mean(delays):.3f} s '
          f'median={statistics.median(delays):.3f} s max={max(delays):.3f} s')


if __name__ == '__main__':
    main()
