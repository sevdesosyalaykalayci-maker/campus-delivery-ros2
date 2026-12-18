"""
plan_executor: run Task 4's multi-stop plans with Nav2 (item 6).

    /fleet/plans (campus_delivery_interfaces/DeliveryPlan, one per robot)
        -> stop names -> poses (campus_layout.yaml locations; a location's ``bays.<robot>``
           pose wins over its ``pose`` so two robots at one place do not queue; consecutive
           stops at the same place are merged into one waypoint)
        -> every gate crossing is driven straight: two poses on the gate's axis, before and
           behind it, facing the way through (gates.py): around a stop behind a gate
           (``narrow_only``) in and out, and on any leg that crosses a gate this robot fits
           through (parameters gate_approach, gate_approach_dist)
        -> /<robot_id>/follow_waypoints (nav2_msgs/action/FollowWaypoints, frame "map";
           waypoint_follower waits 2 s at every waypoint = load / unload)

A new plan for a robot replaces (cancels) its running one; an empty plan just cancels.
Outputs:
  /fleet/robot_status (RobotStatus, 2 Hz per robot): pose, state (IDLE / NAVIGATING /
      BLOCKED while giving way), onboard_request_ids, current_target_location.
      NAVIGATING also while the robot runs a Nav2 goal that did NOT come from a plan
      (e.g. Task 4's depot sends /heavy/navigate_to_pose directly; RViz goals): read from
      /<ns>/navigate_to_pose/_action/status.  current_target_location stays empty then.
  /<robot_id>/plan_execution (std_msgs/String, JSON) on every change:
      {"plan": n, "state": "running|succeeded|failed|canceled", "current_stop": i,
       "stops": [...], "missed_stops": [...], "elapsed_s": t}
current_load_kg / capacity_kg stay 0: weights are not in DeliveryPlan (Task 4 can fill).
Turn off with navigation.launch.py executor:=false if Task 4 runs its own executor.
"""
from dataclasses import dataclass, field
import json
import math
import os
from typing import Dict, List, Optional, Sequence, Tuple

from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from campus_delivery_interfaces.msg import DeliveryPlan, PlanStop, RobotStatus
from campus_delivery_navigation.gates import (crossed_gate, crossing_poses, Gate,
                                              gates_from_walls, path_gate_crossing, side,
                                              stop_gates)
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
import tf2_ros
import yaml

Pose2D = Tuple[float, float, float]


@dataclass
class Waypoint:
    location: str
    pose: Pose2D
    stops: List[int] = field(default_factory=list)   # indices into the plan's stops
    aux: bool = False        # gate approach pose, not a stop (never "missed")


def robot_locations(layout_locations: Dict[str, dict], robot: str,
                    extra_bays: Optional[Dict[str, Dict[str, Sequence[float]]]] = None
                    ) -> Dict[str, Pose2D]:
    """
    Location name -> pose for one robot.

    Order: the place's ``bays.<robot>`` in campus_layout.yaml (Task 1), then
    ``extra_bays[place][robot]`` (config/bays.yaml, Task 3), then the place's ``pose``.
    """
    extra_bays = extra_bays or {}
    out = {}
    for name, entry in layout_locations.items():
        pose = entry.get('bays', {}).get(robot) or extra_bays.get(name, {}).get(robot) \
            or entry['pose']
        out[name] = tuple(float(v) for v in pose)
    return out


def plan_to_waypoints(stop_locations: Sequence[str],
                      locations: Dict[str, Pose2D]) -> List[Waypoint]:
    """Merge consecutive stops at the same location; raise KeyError for unknown names."""
    out: List[Waypoint] = []
    for i, name in enumerate(stop_locations):
        if name not in locations:
            raise KeyError(f'unknown location "{name}"')
        if out and out[-1].location == name:
            out[-1].stops.append(i)
        else:
            out.append(Waypoint(name, tuple(locations[name]), [i]))
    return out


def add_gate_crossings(waypoints: Sequence[Waypoint], at_stop: Dict[str, Gate],
                       on_the_way: Sequence[Gate], dist: float,
                       start: Optional[Tuple[float, float]] = None) -> List[Waypoint]:
    """
    Insert straight gate crossings (pairs of aux waypoints) into a waypoint list.

    ``at_stop``: location -> gate it lies behind; the robot enters before the stop (unless it
    already stands on that side, within 6 m) and leaves after it (unless it is the last stop).
    ``on_the_way``: other gates; a leg whose straight line crosses one of their fences gets a
    crossing.  ``start``: the robot's position (map) when the plan begins, if known.
    """
    out: List[Waypoint] = []

    def cross(gate: Gate, toward, name):
        for pose in crossing_poses(gate, toward, dist):
            out.append(Waypoint(name, tuple(pose), [], aux=True))

    prev = start
    for k, w in enumerate(waypoints):
        here = (w.pose[0], w.pose[1])
        gate = None if w.aux else at_stop.get(w.location)
        if gate is not None:
            already_in = (prev is not None and side(gate, prev) * side(gate, here) > 0.0
                          and math.dist(prev, here) < 6.0)
            if not already_in:
                cross(gate, here, f'{w.location}:gate_in')
        elif prev is not None:
            other = crossed_gate(prev, here, on_the_way)
            if other is not None:
                cross(other, here, f'{other.name}:cross')
        out.append(w)
        prev = here
        if gate is not None and k < len(waypoints) - 1:
            outside = (2 * gate.center[0] - here[0], 2 * gate.center[1] - here[1])
            cross(gate, outside, f'{w.location}:gate_out')
            prev = out[-1].pose[:2]
    return out


def insert_crossing(ex: 'Execution', i: int, gate: Gate, toward, dist: float):
    """Insert a straight crossing of ``gate`` before waypoint i; shift retry counters."""
    pair = [Waypoint(f'{gate.name}:cross', tuple(p), [], aux=True)
            for p in crossing_poses(gate, toward, dist)]
    ex.waypoints[i:i] = pair
    n = len(pair)
    ex.attempts = {(k + n if k >= i else k): v for k, v in ex.attempts.items()}
    ex.missed = [k + n if k >= i else k for k in ex.missed]


def target_index(waypoints: Sequence[Waypoint], i: int) -> int:
    """Index of the stop the robot is heading for at waypoint i (skips gate poses)."""
    for k in range(max(i, 0), len(waypoints)):
        if not waypoints[k].aux:
            return k
    for k in range(min(i, len(waypoints)) - 1, -1, -1):
        if not waypoints[k].aux:
            return k
    return 0


# action_msgs/GoalStatus STATUS_ACCEPTED, STATUS_EXECUTING, STATUS_CANCELING
ACTIVE_GOAL_STATES = (1, 2, 3)


def nav_goal_active(statuses: Sequence[int]) -> bool:
    """Return True if any Nav2 action goal in a GoalStatusArray is still running."""
    return any(s in ACTIVE_GOAL_STATES for s in statuses)


def onboard_after(stops: Sequence[Tuple[int, str]], done: int) -> List[str]:
    """Request ids picked up but not dropped off within the first ``done`` stops."""
    onboard: List[str] = []
    for action, req in list(stops)[:done]:
        if action == PlanStop.PICKUP and req not in onboard:
            onboard.append(req)
        elif action == PlanStop.DROPOFF and req in onboard:
            onboard.remove(req)
    return onboard


@dataclass
class Execution:
    plan_no: int
    plan: DeliveryPlan
    waypoints: List[Waypoint]
    start: float
    state: str = 'running'
    current_wp: int = 0
    missed: List[int] = field(default_factory=list)   # waypoint indices
    goal_handle: object = None
    base: int = 0                                      # index of waypoint 0 of the goal
    attempts: Dict[int, int] = field(default_factory=dict)
    gen: int = 0               # goal generation: callbacks of a replaced goal are ignored
    handled: set = field(default_factory=set)   # (waypoint id, gate) crossings added late


class PlanExecutor(Node):

    def __init__(self):
        super().__init__('plan_executor')
        self.robots = list(self.declare_parameter('robots', ['heavy', 'agile']).value)
        layout_file = self.declare_parameter('layout_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_gazebo'), 'config',
            'campus_layout.yaml')
        with open(layout_file) as f:
            layout = yaml.safe_load(f)
        layout_locations = layout['locations']
        bays_file = self.declare_parameter('bays_file', '').value or os.path.join(
            get_package_share_directory('campus_delivery_navigation'), 'config', 'bays.yaml')
        extra = {}
        if os.path.exists(bays_file):
            with open(bays_file) as f:
                extra = (yaml.safe_load(f) or {}).get('bays', {}) or {}
        self.locations = {r: robot_locations(layout_locations, r, extra) for r in self.robots}
        # straight crossings of narrow gates (known issue 18); false = old behaviour
        self.gate_approach = bool(self.declare_parameter('gate_approach', True).value)
        self.gate_dist = float(self.declare_parameter('gate_approach_dist', 1.5).value)
        self.at_stop = stop_gates(layout) if self.gate_approach else {}
        robots_file = os.path.join(get_package_share_directory('campus_delivery_navigation'),
                                   'config', 'robots.yaml')
        with open(robots_file) as f:
            robot_values = yaml.safe_load(f)
        gates = gates_from_walls(layout.get('walls', {}) or {}) if self.gate_approach else []
        self.on_the_way = {}
        for r in self.robots:
            fp = yaml.safe_load(str(robot_values.get(r, {}).get('footprint', '[]'))) or []
            width = 2 * min((min(abs(x), abs(y)) for x, y in fp), default=0.0)
            self.on_the_way[r] = [g for g in gates if width < g.gap
                                  and g not in self.at_stop.values()]
            self.get_logger().info(f'[{r}] gates to cross straight: '
                                   f'{[g.name for g in self.on_the_way[r]]}')
        for place, g in self.at_stop.items():
            self.get_logger().info(f'gate approach for {place}: {g.name} at {g.center}')
        for place, per_robot in extra.items():
            self.get_logger().info(f'bays at {place}: {per_robot}')
        self.max_retries = int(self.declare_parameter('max_retries', 3).value)
        self.retry_delay = float(self.declare_parameter('retry_delay', 3.0).value)
        self.wp_clients = {r: ActionClient(self, FollowWaypoints, f'/{r}/follow_waypoints')
                           for r in self.robots}
        self.exec: Dict[str, Execution] = {}
        self.yielding = {r: False for r in self.robots}
        self.count = 0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.status_pub = self.create_publisher(RobotStatus, '/fleet/robot_status', 10)
        self.exec_pub = {r: self.create_publisher(String, f'/{r}/plan_execution', 10)
                         for r in self.robots}
        for r in self.robots:
            self.create_subscription(Bool, f'/{r}/yielding',
                                     lambda m, r=r: self.yielding.__setitem__(r, m.data), 10)
        self.nav_active = {r: False for r in self.robots}
        for r in self.robots:
            self.create_subscription(
                GoalStatusArray, f'/{r}/navigate_to_pose/_action/status',
                lambda m, r=r: self.nav_active.__setitem__(
                    r, nav_goal_active([s.status for s in m.status_list])), 10)
        self.create_subscription(DeliveryPlan, '/fleet/plans', self._on_plan, 10)
        # gates the PLANNED path goes through (not only those the straight line cuts)
        for r in self.robots:
            if self.on_the_way.get(r):
                self.create_subscription(Path, f'/{r}/plan',
                                         lambda m, r=r: self._on_nav_path(r, m), 10)
        self.create_timer(0.5, self._publish_status)

    def _position(self, r):
        """Return (x, y) of robot r in map, or None without TF."""
        try:
            t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- plans -------------------------------------------------------------------
    def _on_plan(self, plan: DeliveryPlan):
        r = plan.robot_id
        if r not in self.wp_clients:
            return
        old = self.exec.get(r)
        if old is not None and old.state == 'running' and old.goal_handle is not None:
            old.goal_handle.cancel_goal_async()
            old.state = 'canceled'
            self._report(r, old)
        if not plan.stops:
            self.exec.pop(r, None)
            return
        try:
            wps = add_gate_crossings(
                plan_to_waypoints([s.location for s in plan.stops], self.locations[r]),
                self.at_stop, self.on_the_way[r], self.gate_dist, self._position(r))
        except KeyError as e:
            self.get_logger().error(f'[{r}] plan rejected: {e}')
            return
        self.count += 1
        ex = Execution(self.count, plan, wps, self._now())
        self.exec[r] = ex
        if not self.wp_clients[r].wait_for_server(timeout_sec=2.0):
            ex.state = 'failed'
            self.get_logger().error(f'[{r}] /{r}/follow_waypoints not available')
            self._report(r, ex)
            return
        self.get_logger().info(f'[{r}] plan {ex.plan_no}: ' +
                               ' -> '.join(w.location for w in wps))
        self._send(r, ex, 0)
        self._report(r, ex)

    def _on_nav_path(self, r, msg: Path):
        """Planner path of robot r: add a straight crossing for a gate it goes through."""
        ex = self.exec.get(r)
        if ex is None or ex.state != 'running' or ex.goal_handle is None:
            return
        i = ex.current_wp
        if i >= len(ex.waypoints) or ex.waypoints[i].aux:
            return
        pos = self._position(r)
        if pos is None or not msg.poses:
            return
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        hit = path_gate_crossing(pts, self.on_the_way[r], pos)
        if hit is None:
            return
        gate, behind = hit
        key = (id(ex.waypoints[i]), gate.name)
        if key in ex.handled:
            return
        ex.handled.add(key)
        insert_crossing(ex, i, gate, behind, self.gate_dist)
        self.get_logger().info(f'[{r}] path to {ex.waypoints[i + 2].location} goes through '
                               f'{gate.name}: straight crossing added, resending')
        self._send(r, ex, i)        # the new goal replaces the running one

    def _send(self, r, ex: Execution, start: int):
        """Send waypoints[start:] (waypoint_follower stops at the first failure)."""
        if ex.state != 'running' or self.exec.get(r) is not ex:
            return
        ex.gen += 1
        gen = ex.gen
        ex.base = ex.current_wp = start
        goal = FollowWaypoints.Goal()
        for w in ex.waypoints[start:]:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = w.pose[0], w.pose[1]
            p.pose.orientation.z = math.sin(w.pose[2] / 2)
            p.pose.orientation.w = math.cos(w.pose[2] / 2)
            goal.poses.append(p)
        fut = self.wp_clients[r].send_goal_async(
            goal, feedback_callback=lambda fb, ex=ex: (
                gen == ex.gen and self._on_feedback(r, ex, fb)))
        fut.add_done_callback(lambda f, ex=ex: self._on_accepted(r, ex, f, gen))

    def _on_accepted(self, r, ex: Execution, fut, gen: int = 0):
        handle = fut.result()
        if gen != ex.gen:                   # replaced (gate crossing added) meanwhile
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            ex.state = 'failed'
            self._report(r, ex)
            return
        ex.goal_handle = handle
        if ex.state == 'canceled':          # replaced before it was accepted
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(
            lambda f: gen == ex.gen and self._on_result(r, ex, f))

    def _on_feedback(self, r, ex: Execution, fb):
        i = ex.base + int(fb.feedback.current_waypoint)
        if i != ex.current_wp:
            ex.current_wp = i
            self._report(r, ex)

    def _on_result(self, r, ex: Execution, fut):
        res = fut.result()
        if ex.state != 'running':
            return
        failed = [ex.base + int(m.index) for m in res.result.missed_waypoints]
        if res.status == GoalStatus.STATUS_SUCCEEDED and not failed:
            ex.current_wp = len(ex.waypoints)
            ex.state = 'failed' if ex.missed else 'succeeded'
            self._report(r, ex)
            return
        # a waypoint failed (blocked, start occupied by a pedestrian, closed path ...):
        # retry it after a pause, give it up after max_retries and go on with the next one
        i = failed[0] if failed else ex.current_wp
        ex.attempts[i] = ex.attempts.get(i, 0) + 1
        nxt = i
        # a gate pose is only a help: one retry, then straight on to the stop
        limit = min(1, self.max_retries) if ex.waypoints[i].aux else self.max_retries
        if ex.attempts[i] > limit:
            if not ex.waypoints[i].aux:     # a skipped gate pose is not a missed stop
                ex.missed.append(i)
            nxt = i + 1
            # stop given up (e.g. gate closed): its gate exit poses are pointless too
            while (nxt < len(ex.waypoints) and ex.waypoints[nxt].aux
                    and ex.waypoints[nxt].location == f'{ex.waypoints[i].location}:gate_out'):
                nxt += 1
            self.get_logger().warn(f'[{r}] giving up stop(s) {ex.waypoints[i].stops} '
                                   f'at {ex.waypoints[i].location}')
        else:
            self.get_logger().warn(f'[{r}] {ex.waypoints[i].location} failed, retry '
                                   f'{ex.attempts[i]}/{limit} in '
                                   f'{self.retry_delay:.0f} s')
        if nxt >= len(ex.waypoints):
            ex.current_wp = len(ex.waypoints)
            ex.state = 'failed'
            self._report(r, ex)
            return
        ex.current_wp = nxt
        self._report(r, ex)
        timer = None

        def retry():
            timer.cancel()
            self._send(r, ex, nxt)
        timer = self.create_timer(self.retry_delay, retry)

    # ---- outputs -----------------------------------------------------------------
    def _report(self, r, ex: Execution):
        data = {
            'plan': ex.plan_no, 'state': ex.state,
            'current_stop': ex.waypoints[target_index(ex.waypoints, ex.current_wp)].stops[0]
            if ex.state == 'running' else None,
            'stops': [f'{"P" if s.action == PlanStop.PICKUP else "D"}:{s.request_id}'
                      f'@{s.location}' for s in ex.plan.stops],
            'missed_stops': [i for w in ex.missed for i in ex.waypoints[w].stops],
            'elapsed_s': round(self._now() - ex.start, 1),
        }
        self.exec_pub[r].publish(String(data=json.dumps(data)))
        self.get_logger().info(f'[{r}] {json.dumps(data)}')

    def _publish_status(self):
        for r in self.robots:
            msg = RobotStatus(robot_id=r)
            msg.pose.header.frame_id = 'map'
            msg.pose.header.stamp = self.get_clock().now().to_msg()
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
                msg.pose.pose.position.x = t.transform.translation.x
                msg.pose.pose.position.y = t.transform.translation.y
                msg.pose.pose.orientation = t.transform.rotation
            except tf2_ros.TransformException:
                pass
            ex = self.exec.get(r)
            if ex is None or ex.state != 'running':
                # not on a plan, but maybe on a goal from someone else (depot, RViz)
                if self.nav_active[r]:
                    msg.state = (RobotStatus.BLOCKED if self.yielding[r]
                                 else RobotStatus.NAVIGATING)
                else:
                    msg.state = RobotStatus.IDLE
            else:
                msg.state = RobotStatus.BLOCKED if self.yielding[r] else RobotStatus.NAVIGATING
                wp = ex.waypoints[target_index(ex.waypoints, ex.current_wp)]
                msg.current_target_location = wp.location
                msg.onboard_request_ids = onboard_after(
                    [(s.action, s.request_id) for s in ex.plan.stops], wp.stops[0])
            self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = PlanExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
