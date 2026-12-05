"""
Task allocation and multi-stop route optimisation (ROS-independent core).

Problem: capacitated pickup-and-delivery with priorities and two heterogeneous robots.

* Every request has a pickup and a dropoff location; the pickup must come first.
* A robot's on-board load may never exceed its capacity.
* Locations marked ``narrow_only`` can only be reached by robots that fit narrow passages.
* Objective (seconds): sum over robots of travel + service time, plus a priority penalty
  ``priority_weight * priority * delivery_time`` so urgent cargo is delivered earlier.

Algorithm (baseline, Aşama 6.4 / 7.2):
1. Greedy cheapest insertion: requests are taken in order of priority (then weight);
   each is inserted at the best (robot, pickup position, dropoff position).
2. Local search: repeatedly remove one request and re-insert it at its best place
   (possibly on the other robot) while the total cost decreases.

The distance function is pluggable: Euclidean for now, Nav2 path lengths later (Aşama 6.5).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

PICKUP = 'pickup'
DROPOFF = 'dropoff'

Point = Tuple[float, float]
DistanceFn = Callable[[str, str], float]


@dataclass(frozen=True)
class Location:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    narrow_only: bool = False


@dataclass(frozen=True)
class RobotSpec:
    robot_id: str
    capacity_kg: float
    speed_mps: float
    fits_narrow: bool
    start_location: str


@dataclass(frozen=True)
class Request:
    request_id: str
    weight_kg: float
    pickup: str
    dropoff: str
    priority: int = 1          # 1 (low) .. 5 (urgent)


@dataclass(frozen=True)
class Stop:
    location: str
    action: str                # PICKUP | DROPOFF
    request_id: str


@dataclass
class Plan:
    robot_id: str
    stops: List[Stop] = field(default_factory=list)
    distance_m: float = 0.0
    duration_s: float = 0.0


@dataclass
class PlannerConfig:
    service_time_s: float = 20.0        # loading / unloading time at a stop
    priority_weight: float = 0.05       # penalty per (priority * second until delivery)
    return_to_start: bool = False
    max_improvement_rounds: int = 50


def euclidean(locations: Dict[str, Location]) -> DistanceFn:
    def dist(a: str, b: str) -> float:
        la, lb = locations[a], locations[b]
        return math.hypot(la.x - lb.x, la.y - lb.y)
    return dist


def load_locations(layout: dict) -> Dict[str, Location]:
    """Build locations from the ``locations`` section of campus_layout.yaml."""
    out = {}
    for name, entry in layout['locations'].items():
        x, y, yaw = entry['pose']
        out[name] = Location(name, float(x), float(y), float(yaw),
                             bool(entry.get('narrow_only', False)))
    return out


class Planner:

    def __init__(self, robots: Sequence[RobotSpec], locations: Dict[str, Location],
                 distance: Optional[DistanceFn] = None,
                 config: Optional[PlannerConfig] = None):
        self.robots = {r.robot_id: r for r in robots}
        self.locations = locations
        self.dist = distance or euclidean(locations)
        self.cfg = config or PlannerConfig()

    # ------------------------------------------------------------------ checks
    def eligible(self, robot: RobotSpec, req: Request) -> bool:
        if req.weight_kg > robot.capacity_kg:
            return False
        for loc in (req.pickup, req.dropoff):
            if self.locations[loc].narrow_only and not robot.fits_narrow:
                return False
        return True

    def feasible(self, robot: RobotSpec, stops: Sequence[Stop],
                 requests: Dict[str, Request]) -> bool:
        load = 0.0
        picked = set()
        for s in stops:
            req = requests[s.request_id]
            if s.action == PICKUP:
                load += req.weight_kg
                picked.add(s.request_id)
                if load > robot.capacity_kg + 1e-9:
                    return False
            else:
                if s.request_id not in picked:
                    return False
                load -= req.weight_kg
        return True

    # -------------------------------------------------------------------- cost
    def route_cost(self, robot: RobotSpec, stops: Sequence[Stop],
                   requests: Dict[str, Request]) -> Tuple[float, float, float]:
        """Return (objective, distance_m, duration_s) of a robot's route."""
        pos = robot.start_location
        t = 0.0
        d = 0.0
        penalty = 0.0
        for s in stops:
            leg = self.dist(pos, s.location)
            d += leg
            t += leg / robot.speed_mps + self.cfg.service_time_s
            if s.action == DROPOFF:
                penalty += self.cfg.priority_weight * requests[s.request_id].priority * t
            pos = s.location
        if self.cfg.return_to_start and stops:
            leg = self.dist(pos, robot.start_location)
            d += leg
            t += leg / robot.speed_mps
        return t + penalty, d, t

    # --------------------------------------------------------------- insertion
    def best_insertion(self, robot: RobotSpec, stops: List[Stop], req: Request,
                       requests: Dict[str, Request]) -> Tuple[float, Optional[List[Stop]]]:
        if not self.eligible(robot, req):
            return math.inf, None
        base = self.route_cost(robot, stops, requests)[0]
        best = (math.inf, None)
        p, q = Stop(req.pickup, PICKUP, req.request_id), Stop(req.dropoff, DROPOFF, req.request_id)
        n = len(stops)
        for i in range(n + 1):
            with_p = stops[:i] + [p] + stops[i:]
            for j in range(i + 1, n + 2):
                cand = with_p[:j] + [q] + with_p[j:]
                if not self.feasible(robot, cand, requests):
                    continue
                delta = self.route_cost(robot, cand, requests)[0] - base
                if delta < best[0]:
                    best = (delta, cand)
        return best

    def _insert_everywhere(self, routes: Dict[str, List[Stop]], req: Request,
                           requests: Dict[str, Request]) -> bool:
        best_delta, best_robot, best_route = math.inf, None, None
        for rid, robot in self.robots.items():
            delta, cand = self.best_insertion(robot, routes[rid], req, requests)
            if cand is not None and delta < best_delta:
                best_delta, best_robot, best_route = delta, rid, cand
        if best_robot is None:
            return False
        routes[best_robot] = best_route
        return True

    def total_cost(self, routes: Dict[str, List[Stop]], requests: Dict[str, Request]) -> float:
        return sum(self.route_cost(self.robots[r], s, requests)[0] for r, s in routes.items())

    # -------------------------------------------------------------------- main
    def plan(self, requests: Sequence[Request]) -> Tuple[Dict[str, Plan], List[str]]:
        """
        Allocate requests to robots and order their stops.

        Returns (plans by robot id, ids of requests no robot can serve).
        """
        by_id = {r.request_id: r for r in requests}
        for r in requests:
            for loc in (r.pickup, r.dropoff):
                if loc not in self.locations:
                    raise ValueError(f'request {r.request_id}: unknown location "{loc}"')

        routes: Dict[str, List[Stop]] = {rid: [] for rid in self.robots}
        rejected: List[str] = []
        order = sorted(requests, key=lambda r: (-r.priority, -r.weight_kg, r.request_id))
        for req in order:
            if not self._insert_everywhere(routes, req, by_id):
                rejected.append(req.request_id)

        # local search: relocate one request at a time while it helps
        assigned = [r for r in order if r.request_id not in rejected]
        for _ in range(self.cfg.max_improvement_rounds):
            improved = False
            for req in assigned:
                before = self.total_cost(routes, by_id)
                trial = {rid: [s for s in st if s.request_id != req.request_id]
                         for rid, st in routes.items()}
                self._insert_everywhere(trial, req, by_id)
                if self.total_cost(trial, by_id) < before - 1e-6:
                    routes = trial
                    improved = True
            if not improved:
                break

        plans = {}
        for rid, stops in routes.items():
            _, d, t = self.route_cost(self.robots[rid], stops, by_id)
            plans[rid] = Plan(rid, stops, d, t)
        return plans, rejected
