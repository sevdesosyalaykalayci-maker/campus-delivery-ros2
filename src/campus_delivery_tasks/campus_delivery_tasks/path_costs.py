"""
Live path costs: Nav2 path lengths between campus locations, kept up to date during a mission.

The planner's distance function reads a matrix ``{a: {b: metres}}`` (see
:func:`campus_delivery_tasks.mobile_depot.matrix_distance`); :class:`LivePathCosts` fills
that same dict in place with ``/<robot>/compute_path_to_pose`` results, so every new plan
uses the latest shortest-path lengths (costmaps change with pedestrians and the other
robot).

The planner_server also serves the robot's own navigation: a request while the robot is
driving would preempt the navigator's replanning.  The caller therefore lets requests out
only while the robot stands still (``step(allowed=True)``).  Failed requests do not
overwrite a known length, so a planner timeout never makes a place look unreachable.
"""
from collections import deque
import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient


def path_length(poses) -> float:
    pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class LivePathCosts:
    """Background queue of ComputePathToPose requests that update a shared matrix."""

    def __init__(self, node, robot: str, poses: dict, matrix: dict, timeout_s: float = 6.0,
                 planner_id: str = 'GridBased'):
        self.node, self.poses, self.matrix = node, poses, matrix
        self.timeout_s, self.planner_id = timeout_s, planner_id
        self.client = ActionClient(node, ComputePathToPose, f'/{robot}/compute_path_to_pose')
        self.queue = deque()
        self.busy = None                # (a, b, wall start, request no)
        self.no = 0
        self.done = self.failed = 0

    # ---------------------------------------------------------------- queue
    def request(self, pairs, urgent: bool = False):
        """Queue ``(a, b)`` pairs (``urgent``: before everything else, in order)."""
        pairs = [(a, b) for a, b in pairs if a != b and a in self.poses and b in self.poses]
        queued = set(self.queue)
        if urgent:
            for p in reversed(pairs):
                if p in queued:
                    self.queue.remove(p)
                self.queue.appendleft(p)
        else:
            self.queue.extend(p for p in pairs if p not in queued)

    def all_pairs(self):
        names = sorted(self.poses)
        return [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]

    def pending(self, pairs) -> bool:
        """Return True while any of ``pairs`` is queued or being computed."""
        want = set(pairs)
        if self.busy is not None and (self.busy[0], self.busy[1]) in want:
            return True
        return any(p in want for p in self.queue)

    @property
    def idle(self) -> bool:
        return self.busy is None and not self.queue

    # ---------------------------------------------------------------- driving
    def step(self, allowed: bool):
        """Call periodically; sends the next request when allowed and nothing is running."""
        if self.busy is not None and time.monotonic() - self.busy[2] > self.timeout_s:
            self.node.get_logger().warn(f'path cost {self.busy[0]} -> {self.busy[1]}: timeout')
            self.failed += 1
            self.busy = None
        if self.busy is not None or not allowed or not self.queue:
            return
        if not self.client.server_is_ready():
            return
        a, b = self.queue.popleft()
        self.no += 1
        no = self.no
        self.busy = (a, b, time.monotonic(), no)
        goal = ComputePathToPose.Goal()
        goal.start, goal.goal = self._pose(self.poses[a]), self._pose(self.poses[b])
        goal.use_start, goal.planner_id = True, self.planner_id

        def finish(length):
            if self.busy is None or self.busy[3] != no:
                return                                  # timed out meanwhile
            self.busy = None
            if length is None:
                self.failed += 1
                return
            self.done += 1
            self.matrix.setdefault(a, {})[b] = length
            self.matrix.setdefault(b, {})[a] = length

        def result(fut):
            res = fut.result()
            poses = res.result.path.poses if res is not None else []
            finish(round(path_length(poses), 2) if len(poses) > 1 else None)

        def accepted(fut):
            handle = fut.result()
            if handle is None or not handle.accepted:
                finish(None)
                return
            handle.get_result_async().add_done_callback(result)
        self.client.send_goal_async(goal).add_done_callback(accepted)

    def _pose(self, xyyaw):
        x, y, yaw = xyyaw
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p
