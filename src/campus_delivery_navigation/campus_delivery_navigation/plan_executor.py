"""
plan_executor: run Task 4's multi-stop plans with Nav2 (item 6).

    /fleet/plans (campus_delivery_interfaces/DeliveryPlan, one per robot)
        -> stop names -> poses (campus_layout.yaml locations; a location's ``bays.<robot>``
           pose wins over its ``pose`` so two robots at one place do not queue; consecutive
           stops at the same place are merged into one waypoint)
        -> a stop behind a narrow gate (``narrow_only``) gets a straight approach: a pose in
           front of the gate before it and one behind the gate (facing out) after it
           (gates.py; parameters gate_approach, gate_approach_dist)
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
from campus_delivery_navigation.gates import gate_approaches
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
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


def add_gate_approaches(waypoints: Sequence[Waypoint],
                        approaches: Dict[str, Tuple[Pose2D, Pose2D]]) -> List[Waypoint]:
    """
    Wrap every stop at a location in ``approaches`` in its gate poses.

    The gate's outside pose goes before the stop, its inside pose (facing out) after it;
    no inside pose after the last waypoint (nothing to leave for).
    """
    out: List[Waypoint] = []
    for k, w in enumerate(waypoints):
        gate = approaches.get(w.location)
        if gate is None or w.aux:
            out.append(w)
            continue
        outside, inside = gate
        out.append(Waypoint(f'{w.location}:gate_in', tuple(outside), [], aux=True))
        out.append(w)
        if k < len(waypoints) - 1:
            out.append(Waypoint(f'{w.location}:gate_out', tuple(inside), [], aux=True))
    return out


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
        # straight approach through narrow gates (known issue 18); false = old behaviour
        self.gate_approach = bool(self.declare_parameter('gate_approach', True).value)
        gate_dist = float(self.declare_parameter('gate_approach_dist', 1.5).value)
        self.approaches = gate_approaches(layout, gate_dist) if self.gate_approach else {}
        for place, (outside, inside) in self.approaches.items():
            self.get_logger().info(f'gate approach for {place}: in {outside}, out {inside}')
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
        self.create_timer(0.5, self._publish_status)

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
            wps = add_gate_approaches(
                plan_to_waypoints([s.location for s in plan.stops], self.locations[r]),
                self.approaches)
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

    def _send(self, r, ex: Execution, start: int):
        """Send waypoints[start:] (waypoint_follower stops at the first failure)."""
        if ex.state != 'running' or self.exec.get(r) is not ex:
            return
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
            goal, feedback_callback=lambda fb, ex=ex: self._on_feedback(r, ex, fb))
        fut.add_done_callback(lambda f, ex=ex: self._on_accepted(r, ex, f))

    def _on_accepted(self, r, ex: Execution, fut):
        handle = fut.result()
        if not handle.accepted:
            ex.state = 'failed'
            self._report(r, ex)
            return
        ex.goal_handle = handle
        if ex.state == 'canceled':          # replaced before it was accepted
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(lambda f: self._on_result(r, ex, f))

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
            # stop given up (e.g. gate closed): its gate exit pose is pointless too
            if (nxt < len(ex.waypoints) and ex.waypoints[nxt].aux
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
