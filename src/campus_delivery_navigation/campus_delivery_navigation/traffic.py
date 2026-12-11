"""
Traffic rules between robots (ROS-independent, unit tested in test/test_traffic.py).

Problem: two robots that meet in a corridor both try to go around each other, block each
other and end up in recovery loops.  Rule used here (simple and explainable):

1. Look at each robot's next few metres of planned path (its current Nav2 plan).
2. If two robots are close and those path pieces come closer than
   ``r_a + r_b + margin``, the paths conflict.
3. Who waits:
   * the robot that is ALREADY standing in the other's path goes first (it clears the
     way); the other one waits,
   * otherwise the robot with the LOWER ``priority`` (robots.yaml) waits
     (heavy = 1, agile = 2 -> the big robot waits for the small one).
4. A robot stops waiting when the conflict has been gone for ``release_delay`` seconds.
5. Deadlock breaker: if a robot has waited ``max_wait`` seconds, the roles swap for
   ``swap_time`` seconds (the other robot waits and the first one goes).
6. Same goal: if both goals are closer than ``same_goal_distance`` (two robots sent to
   the same stop), only one can stand there.  The robot that is already near the goal
   (``goal_zone``) keeps it, otherwise the lower priority waits, and the roles never
   swap: swapping here made both robots wait in turns forever (demo run 2026-12-11).

Only robots that are navigating (fresh plan) can cause or receive a wait: a parked robot
is a normal obstacle that the other one plans around (robots_layer in the costmaps).
"""
from dataclasses import dataclass, field
import math
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]


@dataclass
class RobotState:
    name: str
    radius: float
    priority: int
    pose: Optional[Tuple[float, float, float]] = None   # x, y, yaw in "map"
    path: Sequence[Point] = ()                          # latest Nav2 plan, "map" frame
    path_stamp: float = -math.inf                       # time the plan was received (s)
    goal: Optional[Point] = None                        # end of the current full plan


@dataclass
class TrafficParams:
    trigger_distance: float = 6.0   # only robots closer than this can conflict (m)
    lookahead: float = 4.0          # path length checked ahead of each robot (m)
    margin: float = 0.30            # extra gap between the two robot circles (m)
    plan_timeout: float = 3.0       # plan older than this -> robot is not navigating (s)
    release_delay: float = 1.0      # conflict must be gone this long before going on (s)
    max_wait: float = 20.0          # deadlock breaker (s)
    swap_time: float = 10.0         # how long the roles stay swapped (s)
    same_goal_distance: float = 1.5  # goals closer than this = the same stop (m)
    goal_zone: float = 2.0          # a robot this close to its goal already "holds" it (m)


def path_ahead(path: Sequence[Point], pose: Tuple[float, float, float],
               lookahead: float) -> np.ndarray:
    """Points of ``path`` from the point nearest to ``pose`` up to ``lookahead`` metres."""
    start = np.array([[pose[0], pose[1]]])
    if len(path) == 0:
        return start
    pts = np.asarray(path, dtype=float)
    i = int(np.argmin(np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])))
    pts = pts[i:]
    seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
    n = int(np.searchsorted(np.concatenate(([0.0], np.cumsum(seg))), lookahead, 'right'))
    return np.vstack([start, pts[:max(n, 1)]])


def min_distance(a: np.ndarray, b: np.ndarray) -> float:
    d = a[:, None, :] - b[None, :, :]
    return float(np.sqrt((d ** 2).sum(axis=2)).min())


@dataclass
class _Wait:
    since: float              # when this robot started waiting
    last_conflict: float      # last time a conflict asked it to wait


@dataclass
class TrafficRules:
    params: TrafficParams = field(default_factory=TrafficParams)
    waiting: Dict[str, _Wait] = field(default_factory=dict)
    swapped: Dict[Tuple[str, str], float] = field(default_factory=dict)  # pair -> until

    def active(self, r: RobotState, now: float) -> bool:
        return r.pose is not None and now - r.path_stamp <= self.params.plan_timeout

    def same_goal(self, a: RobotState, b: RobotState) -> bool:
        return a.goal is not None and b.goal is not None and math.hypot(
            a.goal[0] - b.goal[0], a.goal[1] - b.goal[1]) < self.params.same_goal_distance

    def _near_goal(self, r: RobotState) -> bool:
        return r.goal is not None and math.hypot(
            r.pose[0] - r.goal[0], r.pose[1] - r.goal[1]) < self.params.goal_zone

    def who_waits(self, a: RobotState, b: RobotState, now: float) -> Optional[str]:
        """Name of the robot that must wait for this pair right now, or None."""
        p = self.params
        if not (self.active(a, now) and self.active(b, now)):
            return None
        if self.same_goal(a, b):
            hi, lo = (a, b) if (a.priority, b.name) > (b.priority, a.name) else (b, a)
            waiter = hi if (self._near_goal(lo) and not self._near_goal(hi)) else lo
            g = waiter.goal
            # a robot far from the shared stop may still drive towards it
            if math.hypot(waiter.pose[0] - g[0], waiter.pose[1] - g[1]) <= p.trigger_distance:
                return waiter.name
        if math.hypot(a.pose[0] - b.pose[0], a.pose[1] - b.pose[1]) > p.trigger_distance:
            return None
        clear = a.radius + b.radius + p.margin
        fa = path_ahead(a.path, a.pose, p.lookahead)
        fb = path_ahead(b.path, b.pose, p.lookahead)
        if min_distance(fa, fb) >= clear:
            return None
        hi, lo = (a, b) if (a.priority, b.name) > (b.priority, a.name) else (b, a)
        f_hi = fa if hi is a else fb
        f_lo = fb if hi is a else fa
        lo_in_way = min_distance(np.array([lo.pose[:2]]), f_hi[1:]) < clear if len(f_hi) > 1 \
            else False
        hi_in_way = min_distance(np.array([hi.pose[:2]]), f_lo[1:]) < clear if len(f_lo) > 1 \
            else False
        waiter = hi if (lo_in_way and not hi_in_way) else lo
        key = tuple(sorted((a.name, b.name)))
        if self.swapped.get(key, -math.inf) > now:
            waiter = b if waiter is a else a
        return waiter.name

    def step(self, robots: Sequence[RobotState], now: float) -> Dict[str, bool]:
        """Update the rules and return {robot name: must wait}."""
        p = self.params
        asked: Dict[str, Tuple[str, str]] = {}
        for i, a in enumerate(robots):
            for b in robots[i + 1:]:
                w = self.who_waits(a, b, now)
                if w is not None:
                    asked[w] = tuple(sorted((a.name, b.name)))
        for name in asked:
            st = self.waiting.get(name)
            if st is None:
                self.waiting[name] = _Wait(since=now, last_conflict=now)
            else:
                st.last_conflict = now
        by_name = {r.name: r for r in robots}
        for name, st in list(self.waiting.items()):
            if now - st.last_conflict > p.release_delay:
                del self.waiting[name]
            elif now - st.since > p.max_wait and name in asked and not self.same_goal(
                    *(by_name[n] for n in asked[name])):
                # deadlock breaker: let this robot go, make the other one wait instead
                self.swapped[asked[name]] = now + p.swap_time
                del self.waiting[name]
        return {r.name: r.name in self.waiting for r in robots}
