"""
mapping_tour: drive every robot through a fixed waypoint tour with Nav2 (repeatable mapping).

Teleop mapping is not repeatable and robots hit buildings (wheel slip -> SLAM map offset,
see PROGRESS 2026-12-07).  This node sends each robot's tour from ``mapping_tour.yaml`` to
its Nav2 ``/<ns>/follow_waypoints`` action, all robots at the same time, and reports
progress; Nav2 plans around obstacles on the live SLAM map.

ros2 run campus_delivery_slam mapping_tour                       # all robots in the file
ros2 run campus_delivery_slam mapping_tour --ros-args -p robots:="['agile']"

Each waypoint's heading points to the next waypoint, so the robot does not turn on the spot
at every point.  If Nav2 aborts (a goal fails), the tour is resent from the failed waypoint
(max_retries times).  ROS parameters: tour_file ('' = package config), robots ([] = all in
file), max_retries (3).
"""
import math
import os

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
import yaml


def tour_poses(points, frame='map'):
    """Return (x, y, yaw) for each point, yaw = heading to the next point (last: previous)."""
    out = []
    for i, (x, y) in enumerate(points):
        if i + 1 < len(points):
            nx, ny = points[i + 1]
            yaw = math.atan2(ny - y, nx - x)
        else:
            yaw = out[-1][2] if out else 0.0
        out.append((float(x), float(y), yaw))
    return out


class MappingTour(Node):

    def __init__(self):
        super().__init__('mapping_tour')
        tour_file = self.declare_parameter('tour_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_slam'), 'config', 'mapping_tour.yaml')
        self.max_retries = self.declare_parameter('max_retries', 3).value
        with open(tour_file) as f:
            tours = yaml.safe_load(f)
        robots = list(self.declare_parameter('robots', ['']).value)
        robots = [r for r in robots if r] or list(tours)
        self.poses, self.tour_clients = {}, {}
        self.offset, self.done_wp, self.retries = {}, {}, {}
        self.pending = set(robots)
        for ns in robots:
            self.poses[ns] = [self._pose(*p) for p in tour_poses(tours[ns])]
            self.tour_clients[ns] = ActionClient(self, FollowWaypoints, f'/{ns}/follow_waypoints')
            self.retries[ns] = 0
            self.get_logger().info(f'[{ns}] waiting for /{ns}/follow_waypoints ...')
            self.tour_clients[ns].wait_for_server()
            self._send(ns, 0)

    @staticmethod
    def _pose(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def _send(self, ns, start):
        """Send waypoints [start:] of the tour (feedback indices are relative to start)."""
        self.offset[ns] = start
        self.done_wp[ns] = start
        goal = FollowWaypoints.Goal(poses=self.poses[ns][start:])
        n = len(self.poses[ns])
        future = self.tour_clients[ns].send_goal_async(
            goal, feedback_callback=lambda fb, ns=ns, n=n: self._on_feedback(ns, n, fb))
        future.add_done_callback(lambda f, ns=ns: self._on_accepted(ns, f))
        self.get_logger().info(f'[{ns}] sent waypoints {start + 1}..{n}')

    def _on_feedback(self, ns, n, fb):
        wp = self.offset[ns] + fb.feedback.current_waypoint
        if self.done_wp[ns] != wp:
            self.done_wp[ns] = wp
            self.get_logger().info(f'[{ns}] waypoint {wp + 1}/{n}')

    def _on_accepted(self, ns, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error(f'[{ns}] tour rejected')
            self.pending.discard(ns)
            return
        handle.get_result_async().add_done_callback(lambda f, ns=ns: self._on_result(ns, f))

    def _on_result(self, ns, future):
        res = future.result()
        if res.status == GoalStatus.STATUS_SUCCEEDED and not res.result.missed_waypoints:
            self.get_logger().info(f'[{ns}] tour finished, missed waypoints: 0')
            self.pending.discard(ns)
            return
        # Nav2 aborts when a goal fails (e.g. right after start-up, before the costmaps have
        # the SLAM map): retry from the waypoint that failed, a few times, after a short wait
        if self.retries[ns] < self.max_retries:
            self.retries[ns] += 1
            start = self.done_wp[ns]
            self.get_logger().warn(f'[{ns}] tour ended (status {res.status}) at waypoint '
                                   f'{start + 1}, retry {self.retries[ns]}/{self.max_retries}')
            timer = None

            def retry():
                timer.cancel()
                self._send(ns, start)
            timer = self.create_timer(3.0, retry)
            return
        self.get_logger().error(f'[{ns}] tour ended (status {res.status}), '
                                f'missed waypoints: {len(self.poses[ns]) - self.done_wp[ns]}')
        self.pending.discard(ns)


def main():
    rclpy.init()
    node = MappingTour()
    try:
        while rclpy.ok() and node.pending:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info('done')
        node.destroy_node()
        rclpy.try_shutdown()
