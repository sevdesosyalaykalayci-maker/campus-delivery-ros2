"""
nav_metrics: navigation metrics for the report (madde 7).

One CSV row per Nav2 navigate_to_pose goal of every robot (follow_waypoints runs one per
waypoint, so every leg of a multi-stop plan is a row):

    robot, goal, start_s, duration_s, result, distance_m, replans, recoveries,
    yield_s, min_clearance_m, collisions, near_misses

* replans      new /<ns>/plan to the SAME goal whose path moved > ``replan_deviation`` m
               (Nav2 replans every second; only real changes count)
* recoveries   NavigateToPose feedback number_of_recoveries
* yield_s      time spent giving way (/<ns>/yielding)
* clearance    gap between the robot's real body (robots.yaml ``body``) and
               - every LiDAR point (walls, benches, pedestrians), - the other robots' bodies
               (TF; heavy's LiDAR cannot see agile), - pedestrians (/pedestrians/poses)
* collisions   clearance dropped below ``collision_distance`` (0.03 m); near_misses: below
               ``near_miss_distance`` (0.20 m). Each counted once until clearance recovers.

Output: <output_dir>/nav_metrics_<date>_<time>.csv (default ~/.ros/campus_metrics) and
/fleet/nav_metrics (std_msgs/String, one JSON object per row).
"""
import csv
from dataclasses import dataclass
import datetime
import json
import math
import os
from typing import Dict, Optional, Sequence

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import tf2_ros

TERMINAL = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
            GoalStatus.STATUS_CANCELED: 'canceled'}
FIELDS = ['robot', 'goal', 'start_s', 'duration_s', 'result', 'distance_m', 'replans',
          'recoveries', 'yield_s', 'min_clearance_m', 'collisions', 'near_misses']


def rect_distance(px: np.ndarray, py: np.ndarray, length: float, width: float) -> np.ndarray:
    """Distance of points (robot frame) to a centred length x width box; 0 inside."""
    dx = np.maximum(np.abs(px) - length / 2, 0.0)
    dy = np.maximum(np.abs(py) - width / 2, 0.0)
    return np.hypot(dx, dy)


def box_outline(cx, cy, yaw, length, width, step=0.05):
    """Points on the outline of a box (cx, cy, yaw) in the caller's frame."""
    n_l, n_w = max(int(length / step), 1), max(int(width / step), 1)
    xs = np.concatenate([np.linspace(-length / 2, length / 2, n_l)] * 2 +
                        [np.full(n_w, -length / 2), np.full(n_w, length / 2)])
    ys = np.concatenate([np.full(n_l, -width / 2), np.full(n_l, width / 2)] +
                        [np.linspace(-width / 2, width / 2, n_w)] * 2)
    c, s = math.cos(yaw), math.sin(yaw)
    return cx + c * xs - s * ys, cy + s * xs + c * ys


def path_deviation(new: Sequence, old: Sequence) -> float:
    """Largest distance from a point of ``new`` to the nearest point of ``old`` (m)."""
    if len(new) == 0 or len(old) == 0:
        return 0.0
    a = np.asarray(new, dtype=float)[::5]
    b = np.asarray(old, dtype=float)
    d = np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])
    return float(d.min(axis=1).max())


@dataclass
class EventCounter:
    """Count threshold crossings with hysteresis (one event per approach)."""

    threshold: float
    rearm: float
    count: int = 0
    armed: bool = True

    def update(self, value: float) -> bool:
        if self.armed and value < self.threshold:
            self.count += 1
            self.armed = False
            return True
        if value > self.rearm:
            self.armed = True
        return False


@dataclass
class GoalRecord:
    goal: str
    start: float
    distance: float = 0.0
    replans: int = 0
    recoveries: int = 0
    yield_s: float = 0.0
    min_clearance: float = math.inf
    collisions: int = 0
    near_misses: int = 0
    goal_xy: Optional[tuple] = None
    last_path: Sequence = ()
    last_xy: Optional[tuple] = None


class NavMetrics(Node):

    def __init__(self):
        super().__init__('nav_metrics')
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        bodies = list(self.declare_parameter('bodies', [1.00, 0.75, 0.42, 0.32]).value)
        self.body = {r: (bodies[2 * i], bodies[2 * i + 1]) for i, r in enumerate(self.robots)}
        self.ped_radius = float(self.declare_parameter('pedestrian_radius', 0.25).value)
        coll = float(self.declare_parameter('collision_distance', 0.03).value)
        near = float(self.declare_parameter('near_miss_distance', 0.20).value)
        self.replan_dev = float(self.declare_parameter('replan_deviation', 0.5).value)
        out_dir = os.path.expanduser(self.declare_parameter(
            'output_dir', '~/.ros/campus_metrics').value)
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(out_dir, f'nav_metrics_{stamp}.csv')
        with open(self.csv_path, 'w', newline='') as f:
            csv.writer(f).writerow(FIELDS)
        self.get_logger().info(f'writing {self.csv_path}')

        self.active: Dict[str, Dict[str, GoalRecord]] = {r: {} for r in self.robots}
        self.done = set()
        self.yielding = {r: False for r in self.robots}
        self.clear = {r: {'scan': math.inf, 'robots': math.inf, 'peds': math.inf}
                      for r in self.robots}
        self.coll = {r: EventCounter(coll, 0.10) for r in self.robots}
        self.near = {r: EventCounter(near, near + 0.15) for r in self.robots}
        self.peds = np.zeros((0, 2))
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(String, '/fleet/nav_metrics', 10)
        for r in self.robots:
            self.create_subscription(GoalStatusArray, f'/{r}/navigate_to_pose/_action/status',
                                     lambda m, r=r: self._on_status(r, m), 10)
            self.create_subscription(NavigateToPose.Impl.FeedbackMessage,
                                     f'/{r}/navigate_to_pose/_action/feedback',
                                     lambda m, r=r: self._on_feedback(r, m), 10)
            self.create_subscription(Path, f'/{r}/plan', lambda m, r=r: self._on_plan(r, m), 10)
            self.create_subscription(LaserScan, f'/{r}/scan',
                                     lambda m, r=r: self._on_scan(r, m), qos_profile_sensor_data)
            self.create_subscription(Bool, f'/{r}/yielding',
                                     lambda m, r=r: self.yielding.__setitem__(r, m.data), 10)
        self.create_subscription(PoseArray, '/pedestrians/poses', self._on_peds, 10)
        self.dt = 0.1
        self.create_timer(self.dt, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose(self, r):
        try:
            t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    # ---- goals -------------------------------------------------------------------
    def _on_status(self, r, msg: GoalStatusArray):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()[:8]
            if gid in self.done:
                continue
            if st.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                if gid not in self.active[r]:
                    self.active[r][gid] = GoalRecord(gid, self._now())
            elif st.status in TERMINAL and gid in self.active[r]:
                self._finish(r, self.active[r].pop(gid), TERMINAL[st.status])
                self.done.add(gid)

    def _on_feedback(self, r, msg):
        rec = self.active[r].get(bytes(msg.goal_id.uuid).hex()[:8])
        if rec is not None:
            rec.recoveries = max(rec.recoveries, int(msg.feedback.number_of_recoveries))

    def _on_plan(self, r, msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not pts:
            return
        for rec in self.active[r].values():
            if rec.goal_xy is None:
                rec.goal_xy, rec.last_path = pts[-1], pts
                continue
            if math.dist(pts[-1], rec.goal_xy) > 0.5:
                continue        # a path to somewhere else (e.g. Görev 4 cost queries)
            if path_deviation(pts, rec.last_path) > self.replan_dev:
                rec.replans += 1
            rec.last_path = pts

    # ---- clearance ---------------------------------------------------------------
    def _on_scan(self, r, msg: LaserScan):
        try:
            t = self.tf_buffer.lookup_transform(f'{r}/base_footprint', msg.header.frame_id,
                                                Time())
        except tf2_ros.TransformException:
            return
        rng = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(rng))
        ok = np.isfinite(rng) & (rng >= msg.range_min) & (rng < msg.range_max)
        if not ok.any():
            self.clear[r]['scan'] = math.inf
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = rng[ok] * np.cos(ang[ok]), rng[ok] * np.sin(ang[ok])
        c, s = math.cos(yaw), math.sin(yaw)
        px = t.transform.translation.x + c * lx - s * ly
        py = t.transform.translation.y + s * lx + c * ly
        self.clear[r]['scan'] = float(rect_distance(px, py, *self.body[r]).min())

    def _on_peds(self, msg: PoseArray):
        self.peds = np.array([[p.position.x, p.position.y] for p in msg.poses]).reshape(-1, 2)

    def _geometry_clearance(self, poses):
        for r in self.robots:
            own = poses.get(r)
            if own is None:
                continue
            c, s = math.cos(own[2]), math.sin(own[2])
            best = math.inf
            for o in self.robots:
                if o == r or poses.get(o) is None:
                    continue
                ox, oy = box_outline(*poses[o], *self.body[o])
                dx, dy = ox - own[0], oy - own[1]
                best = min(best, float(rect_distance(c * dx + s * dy, -s * dx + c * dy,
                                                     *self.body[r]).min()))
            self.clear[r]['robots'] = best
            if len(self.peds):
                dx, dy = self.peds[:, 0] - own[0], self.peds[:, 1] - own[1]
                d = rect_distance(c * dx + s * dy, -s * dx + c * dy, *self.body[r])
                self.clear[r]['peds'] = float((d - self.ped_radius).min())
            else:
                self.clear[r]['peds'] = math.inf

    def _tick(self):
        poses = {r: self._pose(r) for r in self.robots}
        self._geometry_clearance(poses)
        for r in self.robots:
            clearance = min(self.clear[r].values())
            hit = self.coll[r].update(clearance)
            near = self.near[r].update(clearance)
            if hit:
                worst = min(self.clear[r], key=self.clear[r].get)
                self.get_logger().warn(f'[{r}] COLLISION ({worst}, clearance '
                                       f'{clearance:.2f} m)')
            for rec in self.active[r].values():
                rec.min_clearance = min(rec.min_clearance, clearance)
                rec.collisions += int(hit)
                rec.near_misses += int(near)
                rec.yield_s += self.dt if self.yielding[r] else 0.0
                if poses[r] is not None:
                    if rec.last_xy is not None:
                        rec.distance += math.dist(rec.last_xy, poses[r][:2])
                    rec.last_xy = poses[r][:2]

    # ---- output ------------------------------------------------------------------
    def _finish(self, r, rec: GoalRecord, result: str):
        row = {'robot': r, 'goal': rec.goal, 'start_s': round(rec.start, 1),
               'duration_s': round(self._now() - rec.start, 1), 'result': result,
               'distance_m': round(rec.distance, 2), 'replans': rec.replans,
               'recoveries': rec.recoveries, 'yield_s': round(rec.yield_s, 1),
               'min_clearance_m': round(rec.min_clearance, 3)
               if math.isfinite(rec.min_clearance) else '',
               'collisions': rec.collisions, 'near_misses': rec.near_misses}
        with open(self.csv_path, 'a', newline='') as f:
            csv.DictWriter(f, FIELDS).writerow(row)
        self.pub.publish(String(data=json.dumps(row)))
        self.get_logger().info(json.dumps(row))


def main():
    rclpy.init()
    node = NavMetrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
