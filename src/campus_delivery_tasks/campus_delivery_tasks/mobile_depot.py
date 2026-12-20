"""
Delivery tours with a capacity-limited carrier and a *moving* depot (ROS-independent core).

Problem
-------
* X fixed delivery points; each needs ``parcels`` parcels (default 1).
* The carrier robot (agile) carries at most ``capacity`` parcels at a time.
* The depot is itself a slow robot (heavy) that follows a time table: it waits at
  ``location`` from ``arrive_s`` to ``depart_s`` (seconds from mission start), then drives
  to the next stop.  The carrier can only reload while the depot is parked at a stop
  (rendezvous); if it arrives early it waits, and it must finish loading before
  ``depart_s``.
* Objective: finish the last delivery as early as possible (makespan); total distance
  breaks ties.

This is a capacitated vehicle routing problem with a time-dependent depot.

Algorithm
---------
1. **Tours** are groups of deliveries with at most ``capacity`` parcels.
2. For a *fixed* list of tours, an exact dynamic programme chooses for every tour which
   depot stop to reload at and in which order to visit its points.  The state is
   (tour i, depot stop w, last point j) -> earliest time the tour is finished.  Arriving
   earlier is never worse (one can always wait), so the DP is exact.  The order inside a
   tour is an open TSP path solved exactly with Held-Karp (tours are small, Y <= ~10).
3. **Local search** over the tours (start: several sweep / nearest-neighbour splits):
   move a point to another (or a new) tour, swap two points between tours, swap the
   order of two tours.  First-improvement until no move helps or the time limit is hit.

The distance function is pluggable (Euclidean on campus_layout.yaml or a pre-computed
Nav2 path-length matrix, see :func:`matrix_distance`).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import lru_cache
import itertools
import math
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .planning import Location

DistanceFn = Callable[[str, str], float]
INF = math.inf


# ------------------------------------------------------------------------ data types
@dataclass(frozen=True)
class DepotStop:
    """The depot is parked at ``location`` during [arrive_s, depart_s]."""

    location: str
    arrive_s: float
    depart_s: float = INF
    loading_pose: Optional[Tuple[float, float, float]] = None   # where the carrier waits
    depot_pose: Optional[Tuple[float, float, float]] = None     # where the depot parks


@dataclass(frozen=True)
class Delivery:
    delivery_id: str
    location: str
    parcels: int = 1


@dataclass
class CarrierConfig:
    capacity: int                       # max parcels on board (Y)
    speed_mps: float                    # average speed used for time estimates
    start_location: str
    start_time_s: float = 0.0           # mission time when the carrier is at start_location
    load_time_s: float = 30.0           # reload at the depot (per tour)
    unload_time_s: float = 10.0         # hand-over at a delivery point
    return_to_depot: bool = False       # after the last tour, meet the depot again
    time_limit_s: float = 2.0           # local search budget
    distance_weight: float = 1e-3       # tie-break: seconds per metre in the objective


@dataclass
class Tour:
    depot_stop: int                     # index into the schedule
    depot_location: str
    arrive_s: float                     # carrier reaches the rendezvous
    load_start_s: float                 # >= arrive_s (waits for the depot)
    depart_s: float                     # leaves the depot loaded
    deliveries: List[Delivery]
    delivery_times_s: List[float]       # when each delivery is handed over
    end_s: float
    distance_m: float                   # rendezvous leg + delivery legs

    @property
    def wait_s(self) -> float:
        return self.load_start_s - self.arrive_s


@dataclass
class DepotPlan:
    tours: List[Tour] = field(default_factory=list)
    rejected: List[str] = field(default_factory=list)   # delivery ids that cannot be served
    finish_s: float = 0.0
    distance_m: float = 0.0
    final_depot_stop: Optional[int] = None              # when return_to_depot is set

    @property
    def wait_s(self) -> float:
        return sum(t.wait_s for t in self.tours)

    @property
    def feasible(self) -> bool:
        return math.isfinite(self.finish_s)


# --------------------------------------------------------------------- distances
def matrix_distance(matrix: Dict[str, Dict[str, float]],
                    fallback: Optional[DistanceFn] = None) -> DistanceFn:
    """
    Distance from a (possibly partial) matrix ``{a: {b: metres}}``.

    Missing pairs use the symmetric entry, then ``fallback``; ``None``/negative = no path.
    """
    def dist(a: str, b: str) -> float:
        if a == b:
            return 0.0
        for x, y in ((a, b), (b, a)):
            v = matrix.get(x, {}).get(y)
            if v is not None:
                v = float(v)
                return INF if v < 0 else v
        if fallback is None:
            raise KeyError(f'no distance for {a} -> {b}')
        return fallback(a, b)
    return dist


# ----------------------------------------------------------------------- planner
class MobileDepotPlanner:

    EXACT_TOUR_LIMIT = 9                # Held-Karp up to this many points per tour

    def __init__(self, schedule: Sequence[DepotStop], carrier: CarrierConfig,
                 distance: DistanceFn, locations: Optional[Dict[str, Location]] = None):
        if not schedule:
            raise ValueError('depot schedule is empty')
        if carrier.capacity < 1 or carrier.speed_mps <= 0:
            raise ValueError('capacity must be >= 1 and speed_mps > 0')
        for a, b in zip(schedule, schedule[1:]):
            if b.arrive_s < a.depart_s:
                raise ValueError(f'depot schedule not in time order at {b.location}')
        for s in schedule:
            if s.depart_s < s.arrive_s:
                raise ValueError(f'depot stop {s.location}: depart_s < arrive_s')
        self.schedule = list(schedule)
        self.cfg = carrier
        self.locations = locations
        self._d = distance
        self._dist = lru_cache(maxsize=None)(self._d)
        self._path = lru_cache(maxsize=200000)(self._best_paths)

    # -------------------------------------------------------------- tour ordering
    def _travel(self, a: str, b: str) -> float:
        return self._dist(a, b) / self.cfg.speed_mps

    def _best_paths(self, start: str, locs: Tuple[str, ...]):
        """
        Exact open path from ``start`` through all ``locs`` (Held-Karp).

        Returns ``{end_index: (duration_s, distance_m, order)}`` where duration includes
        the unload time at every point; order is a tuple of indices into ``locs``.
        """
        n = len(locs)
        sv = self.cfg.unload_time_s
        if n <= 3:                     # brute force is cheaper for tiny tours
            out = {}
            for perm in itertools.permutations(range(n)):
                pos, d = start, 0.0
                for k in perm:
                    d += self._dist(pos, locs[k])
                    pos = locs[k]
                dur = d / self.cfg.speed_mps + sv * n
                end = perm[-1]
                if end not in out or d < out[end][1]:
                    out[end] = (dur, d, perm)
            return out
        if n > self.EXACT_TOUR_LIMIT:
            return self._heuristic_path(start, locs)
        # dp[(mask, j)] = (distance, prev)
        dp: Dict[Tuple[int, int], Tuple[float, int]] = {}
        for j in range(n):
            dp[(1 << j, j)] = (self._dist(start, locs[j]), -1)
        for mask in range(1, 1 << n):
            for j in range(n):
                cur = dp.get((mask, j))
                if cur is None:
                    continue
                for k in range(n):
                    if mask & (1 << k):
                        continue
                    nm = mask | (1 << k)
                    cand = cur[0] + self._dist(locs[j], locs[k])
                    old = dp.get((nm, k))
                    if old is None or cand < old[0]:
                        dp[(nm, k)] = (cand, j)
        full = (1 << n) - 1
        out = {}
        for j in range(n):
            d, _ = dp[(full, j)]
            order, mask, k = [], full, j
            while k != -1:
                order.append(k)
                prev = dp[(mask, k)][1]
                mask ^= 1 << k
                k = prev
            out[j] = (d / self.cfg.speed_mps + sv * n, d, tuple(reversed(order)))
        return out

    def _heuristic_path(self, start: str, locs: Tuple[str, ...]):
        """Large tours (capacity > EXACT_TOUR_LIMIT): nearest neighbour + 2-opt."""
        n = len(locs)
        rest, pos, order = set(range(n)), start, []
        while rest:
            k = min(rest, key=lambda i: (self._dist(pos, locs[i]), i))
            order.append(k)
            rest.remove(k)
            pos = locs[k]

        def length(o):
            pts = [start] + [locs[i] for i in o]
            return sum(self._dist(a, b) for a, b in zip(pts, pts[1:]))
        best = length(order)
        improved = True
        while improved:
            improved = False
            for i in range(n - 1):
                for j in range(i + 1, n):
                    cand = order[:i] + order[i:j + 1][::-1] + order[j + 1:]
                    c = length(cand)
                    if c < best - 1e-9:
                        order, best, improved = cand, c, True
        return {order[-1]: (best / self.cfg.speed_mps + self.cfg.unload_time_s * n, best,
                            tuple(order))}

    # ------------------------------------------------------------ evaluation (DP)
    def _rendezvous(self, w: int, ready: float, pos: str) -> Tuple[float, float, float]:
        """Return (arrive, load_start, depart) at depot stop w, or depart=INF if missed."""
        stop = self.schedule[w]
        arrive = ready + self._travel(pos, stop.location)
        load_start = max(arrive, stop.arrive_s)
        depart = load_start + self.cfg.load_time_s
        if depart > stop.depart_s + 1e-9:
            return arrive, load_start, INF
        return arrive, load_start, depart

    def evaluate(self, tours: Sequence[Sequence[Delivery]], build: bool = False):
        """
        Best rendezvous + order for a fixed tour sequence.

        Returns (objective, DepotPlan or None).  Objective is INF when infeasible.
        """
        cfg = self.cfg
        W = len(self.schedule)
        # state key: (w, j) ; value: (finish_time, distance, backpointer)
        prev_states = {(None, None): (cfg.start_time_s, 0.0, None)}
        prev_end_loc = {(None, None): cfg.start_location}
        layers = []
        for tour in tours:
            locs = tuple(d.location for d in tour)
            states: Dict[Tuple[int, int], Tuple[float, float, tuple]] = {}
            end_loc: Dict[Tuple[int, int], str] = {}
            for w in range(W):
                paths = self._path(self.schedule[w].location, locs)
                # best way to *leave* stop w loaded, over all previous states
                best = None
                for key, (t, dist, _) in prev_states.items():
                    pos = prev_end_loc[key]
                    _, _, dep = self._rendezvous(w, t, pos)
                    if dep == INF:
                        continue
                    dd = dist + self._dist(pos, self.schedule[w].location)
                    score = (dep, dd)
                    if best is None or score < best[0]:
                        best = (score, key)
                if best is None:
                    continue
                (dep, dd), key = best
                for j, (dur, pd, _) in paths.items():
                    states[(w, j)] = (dep + dur, dd + pd, key)
                    end_loc[(w, j)] = locs[j]
            if not states:
                return INF, None
            layers.append(states)
            prev_states, prev_end_loc = states, end_loc

        final_key, final_w = None, None
        if cfg.return_to_depot and tours:
            best = None
            for key, (t, dist, _) in prev_states.items():
                pos = prev_end_loc[key]
                for w in range(W):
                    arr, ls, dep = self._rendezvous(w, t, pos)
                    if dep == INF:
                        continue
                    score = (ls, dist + self._dist(pos, self.schedule[w].location))
                    if best is None or score < best[0]:
                        best = (score, key, w)
            if best is None:
                return INF, None
            (finish, distance), final_key, final_w = best
        else:
            final_key = min(prev_states, key=lambda k: prev_states[k][:2])
            finish, distance = prev_states[final_key][:2]
        obj = finish + cfg.distance_weight * distance
        if not build:
            return obj, None
        return obj, self._reconstruct(tours, layers, final_key, final_w, finish, distance)

    def _reconstruct(self, tours, layers, key, final_w, finish, distance) -> DepotPlan:
        keys = []
        for states in reversed(layers):
            keys.append(key)
            key = states[key][2]
        keys.reverse()
        plan = DepotPlan(finish_s=finish, distance_m=distance, final_depot_stop=final_w)
        t, pos = self.cfg.start_time_s, self.cfg.start_location
        for tour, (w, j) in zip(tours, keys):
            stop = self.schedule[w]
            arrive, load_start, depart = self._rendezvous(w, t, pos)
            locs = tuple(d.location for d in tour)
            _, _, order = self._path(stop.location, locs)[j]
            dist = self._dist(pos, stop.location)
            here, now, times, ordered = stop.location, depart, [], []
            for k in order:
                dist += self._dist(here, locs[k])
                now += self._travel(here, locs[k]) + self.cfg.unload_time_s
                here = locs[k]
                times.append(now)
                ordered.append(tour[k])
            plan.tours.append(Tour(w, stop.location, arrive, load_start, depart, ordered,
                                   times, now, dist))
            t, pos = now, here
        return plan

    # ------------------------------------------------------------- local search
    def _load(self, tour: Sequence[Delivery]) -> int:
        return sum(d.parcels for d in tour)

    def _split(self, order: Sequence[Delivery]) -> List[List[Delivery]]:
        tours, cur = [], []
        for d in order:
            if cur and self._load(cur) + d.parcels > self.cfg.capacity:
                tours.append(cur)
                cur = []
            cur.append(d)
        if cur:
            tours.append(cur)
        return tours

    def _initial_solutions(self, deliveries: Sequence[Delivery]) -> List[List[List[Delivery]]]:
        sols = []
        # nearest neighbour from the first depot stop
        rest, pos, nn = list(deliveries), self.schedule[0].location, []
        while rest:
            nxt = min(rest, key=lambda d: (self._dist(pos, d.location), d.delivery_id))
            nn.append(nxt)
            rest.remove(nxt)
            pos = nxt.location
        sols.append(self._split(nn))
        # angular sweeps around the centroid (needs coordinates)
        if self.locations:
            pts = [(self.locations[d.location].x, self.locations[d.location].y)
                   for d in deliveries if d.location in self.locations]
            if len(pts) == len(deliveries) and deliveries:
                cx = sum(p[0] for p in pts) / len(pts)
                cy = sum(p[1] for p in pts) / len(pts)
                ang = {d.delivery_id: math.atan2(self.locations[d.location].y - cy,
                                                 self.locations[d.location].x - cx)
                       for d in deliveries}
                by_angle = sorted(deliveries, key=lambda d: (ang[d.delivery_id], d.delivery_id))
                for s in range(0, len(by_angle), max(1, len(by_angle) // 6)):
                    rot = by_angle[s:] + by_angle[:s]
                    sols.append(self._split(rot))
                    sols.append(self._split(list(reversed(rot))))
        return sols

    def _neighbours(self, tours: List[List[Delivery]]):
        n = len(tours)
        # swap order of two tours
        for a in range(n):
            for b in range(a + 1, n):
                t = [list(x) for x in tours]
                t[a], t[b] = t[b], t[a]
                yield t
        # relocate one delivery to another tour or a new tour
        for a in range(n):
            for i, d in enumerate(tours[a]):
                for b in range(n + 1):
                    if b == a:
                        continue
                    if b < n and self._load(tours[b]) + d.parcels > self.cfg.capacity:
                        continue
                    t = [list(x) for x in tours]
                    t[a].pop(i)
                    if b < n:
                        t[b].append(d)
                    else:
                        if len(tours[a]) == 1:
                            continue
                        t.append([d])
                    yield [x for x in t if x]
        # swap two deliveries between tours
        for a in range(n):
            for b in range(a + 1, n):
                la, lb = self._load(tours[a]), self._load(tours[b])
                for i, da in enumerate(tours[a]):
                    for k, db in enumerate(tours[b]):
                        if (la - da.parcels + db.parcels > self.cfg.capacity
                                or lb - db.parcels + da.parcels > self.cfg.capacity):
                            continue
                        t = [list(x) for x in tours]
                        t[a][i], t[b][k] = db, da
                        yield t

    def _with_pinned(self, sols, pinned: List[Delivery]):
        """Start solutions whose first tour holds ``pinned`` (parcels already on board)."""
        out = []
        for sol in sols:
            order = [d for t in sol for d in t]
            out.append([list(pinned)] + [list(t) for t in sol])
            first, rest = list(pinned), []
            for d in order:            # top up the first tour along the same order
                if not rest and self._load(first) + d.parcels <= self.cfg.capacity:
                    first.append(d)
                else:
                    rest.append(d)
            out.append([first] + self._split(rest))
        return out

    def plan(self, deliveries: Sequence[Delivery], pinned: Sequence[str] = ()) -> DepotPlan:
        """
        Best tours for ``deliveries``.

        ``pinned``: ids of parcels that are already on board.  They must all be in the first
        tour (the carrier tops up at the first rendezvous and delivers them with the extra
        parcels it takes there).
        """
        ids = [d.delivery_id for d in deliveries]
        if len(set(ids)) != len(ids):
            raise ValueError('delivery ids must be unique')
        pinned = set(pinned)
        if not pinned <= set(ids):
            raise ValueError('pinned ids must be among the deliveries')
        if self.locations is not None:
            names = [d.location for d in deliveries] + [s.location for s in self.schedule]
            names.append(self.cfg.start_location)
            for name in names:
                if name not in self.locations:
                    raise ValueError(f'unknown location "{name}"')
        on_board = [d for d in deliveries if d.delivery_id in pinned]
        if self._load(on_board) > self.cfg.capacity:
            raise ValueError('pinned parcels exceed the capacity')
        rejected = [d.delivery_id for d in deliveries
                    if (d.parcels > self.cfg.capacity or d.parcels < 1)
                    and d.delivery_id not in pinned]
        todo = [d for d in deliveries if d.delivery_id not in rejected]
        if not todo:
            return DepotPlan(rejected=rejected, finish_s=self.cfg.start_time_s)

        def valid(tours):
            return not pinned or pinned <= {d.delivery_id for d in tours[0]}

        free = [d for d in todo if d.delivery_id not in pinned]
        starts = self._initial_solutions(free) if free else [[]]
        if pinned:
            starts = self._with_pinned(starts, on_board)
        deadline = time.monotonic() + self.cfg.time_limit_s
        best_tours, best_obj = None, INF
        for sol in starts:
            obj, _ = self.evaluate(sol)
            if obj < best_obj:
                best_tours, best_obj = sol, obj
        if best_tours is None:          # nothing feasible from the starts: keep the first
            best_tours = starts[0]

        improved = True
        while improved and time.monotonic() < deadline:
            improved = False
            for cand in self._neighbours(best_tours):
                if not valid(cand):
                    continue
                obj, _ = self.evaluate(cand)
                if obj < best_obj - 1e-6:
                    best_tours, best_obj, improved = cand, obj, True
                    break
                if time.monotonic() >= deadline:
                    break

        _, plan = self.evaluate(best_tours, build=True)
        if plan is None:
            # no tour sequence meets the depot in time
            plan = DepotPlan(rejected=[d.delivery_id for d in todo], finish_s=INF)
        plan.rejected = rejected + plan.rejected
        return plan


# --------------------------------------------------------------------- YAML helpers
def parse_time(v) -> float:
    """Seconds from mission start: a number, ``"90s"``, ``"5m"``, ``"mm:ss"`` or ``"h:mm:ss"``."""
    if v is None:
        return INF
    if isinstance(v, (int, float)):
        return float(v)
    s = str(v).strip().lower()
    if s in ('inf', 'never', '-'):
        return INF
    if s.endswith('m') and ':' not in s:
        return float(s[:-1]) * 60.0
    if s.endswith('s'):
        return float(s[:-1])
    if ':' in s:
        parts = [float(p) for p in s.split(':')]
        total = 0.0
        for p in parts:
            total = total * 60.0 + p
        return total
    return float(s)


def _pose(v) -> Optional[Tuple[float, float, float]]:
    return tuple(float(x) for x in v) if v else None


def delivery_candidates(layout: dict) -> List[str]:
    """
    Locations a random parcel can be addressed to: every named place but the loading center.

    The loading center is the location with ``bays`` (distribution_center): parcels come
    from there, nobody orders one to it.  Places marked ``demo`` (the 3 tours scenario,
    Görev 1 2026-12-20) are left out too, so the seeded missions stay the same.
    """
    return sorted(k for k, v in layout['locations'].items()
                  if not v.get('bays') and not v.get('demo'))


def load_config(cfg: dict) -> Tuple[List[DepotStop], List[Delivery], dict]:
    """
    Read the ``depot_schedule`` / ``deliveries`` / ``carrier`` sections of a mission YAML.

    Returns (schedule, deliveries, carrier kwargs for :class:`CarrierConfig`).  Random
    deliveries (``random_deliveries``) are added by :func:`build_planner`, which knows the
    layout.
    """
    schedule = [DepotStop(str(e['location']), parse_time(e.get('arrive', 0)),
                          parse_time(e.get('depart')),
                          _pose(e.get('loading_pose')), _pose(e.get('depot_pose')))
                for e in cfg['depot_schedule']]
    deliveries = []
    for i, e in enumerate(cfg.get('deliveries') or []):
        if isinstance(e, str):
            deliveries.append(Delivery(f'D{i + 1}', e))
        else:
            deliveries.append(Delivery(str(e.get('id', f'D{i + 1}')), str(e['location']),
                                       int(e.get('parcels', 1))))
    carrier = dict(cfg.get('carrier', {}))
    return schedule, deliveries, carrier


def side_pose(pose: Sequence[float], offset_m: float) -> Tuple[float, float, float]:
    """
    ``offset_m`` to the left (negative: right) of ``pose``, same heading.

    Used to keep the depot's parking pose, the carrier's loading pose and the stop's
    delivery pose apart: two robots sent to the same pose block each other (each is an
    obstacle in the other's costmap), and a delivery at a stop where the depot is parked
    would drive the carrier into the depot.
    """
    x, y, yaw = (float(v) for v in pose[:3])
    return (x - offset_m * math.sin(yaw), y + offset_m * math.cos(yaw), yaw)


def clear_of_buildings(pose: Sequence[float], buildings: Dict[str, Sequence[float]],
                       clearance_m: float) -> Tuple[float, float, float]:
    """
    Push ``pose`` straight away from any building closer than ``clearance_m``.

    ``buildings`` is campus_layout.yaml's ``{name: [cx, cy, size_x, size_y, h]}``.  The
    layout's stop poses are ~1.5 m from the facade: fine for driving in, but a parked heavy
    robot's footprint is then inside the inflated costmap and Nav2 refuses to plan out of it
    ("Start occupied").
    """
    x, y, yaw = (float(v) for v in pose[:3])
    for _ in range(3):
        moved = False
        for cx, cy, sx, sy, *_ in buildings.values():
            gx, gy = abs(x - cx) - sx / 2.0, abs(y - cy) - sy / 2.0
            if max(gx, gy) >= clearance_m or (gx > 0 and gy > 0
                                              and math.hypot(gx, gy) >= clearance_m):
                continue
            if gx >= gy:                       # beside the building: move along x
                x = cx + math.copysign(sx / 2.0 + clearance_m, x - cx)
            else:                              # in front / behind: move along y
                y = cy + math.copysign(sy / 2.0 + clearance_m, y - cy)
            moved = True
        if not moved:
            break
    return (x, y, yaw)


def describe(plan: DepotPlan) -> str:
    """Human readable multi-line summary."""
    lines = []
    for i, t in enumerate(plan.tours, 1):
        stops = ', '.join(f'{d.delivery_id}@{d.location} ({tt:.0f}s)'
                          for d, tt in zip(t.deliveries, t.delivery_times_s))
        lines.append(f'tour {i}: depot#{t.depot_stop}@{t.depot_location} arrive {t.arrive_s:.0f}s'
                     f' load {t.load_start_s:.0f}s (wait {t.wait_s:.0f}s) -> {stops}')
    lines.append(f'finish {plan.finish_s:.0f}s, {plan.distance_m:.0f} m, '
                 f'wait {plan.wait_s:.0f}s, rejected {plan.rejected or "-"}')
    return '\n'.join(lines)


# ------------------------------------------------------------------- dynamic mode
class ParcelGenerator:
    """Random parcels ``P1, P2, ...`` with a random delivery point from ``candidates``."""

    def __init__(self, candidates: Sequence[str], seed: Optional[int] = None,
                 prefix: str = 'P'):
        import random
        if not candidates:
            raise ValueError('no candidate delivery locations')
        self.candidates = list(candidates)
        self.rng = random.Random(seed)
        self.prefix = prefix
        self.count = 0

    def make(self, n: int = 1) -> List[Delivery]:
        out = []
        for _ in range(n):
            self.count += 1
            out.append(Delivery(f'{self.prefix}{self.count}',
                                self.rng.choice(self.candidates)))
        return out


def replan_from(planner: MobileDepotPlanner, pending: Sequence[Delivery], here: str,
                now: float, loading_at: Optional[int] = None, pinned: Sequence[str] = (),
                time_limit_s: Optional[float] = None) -> DepotPlan:
    """
    Plan all ``pending`` parcels from scratch, starting at ``here`` at mission time ``now``.

    Only depot stops still usable after ``now`` are kept.  With ``loading_at`` (index of
    the depot stop the carrier is loading at right now), the first tour is forced to load
    there immediately; later tours use the rest of the schedule.  ``pinned`` parcels are
    already on board and go in the first tour (see :meth:`MobileDepotPlanner.plan`).
    ``Tour.depot_stop`` indices in the result refer to ``planner.schedule``.
    """
    cfg = planner.cfg
    idx, sched = [], []
    if loading_at is not None:
        idx.append(loading_at)
        sched.append(DepotStop(planner.schedule[loading_at].location, now,
                               now + cfg.load_time_s))
    for i, st in enumerate(planner.schedule):
        if i == loading_at:
            # the rest of this stop's window stays usable for later tours (the carrier can
            # come back here); without it a reload at the last stop (depart = inf) leaves
            # room for one tour only and everything beyond capacity is rejected
            if st.depart_s >= now + 2 * cfg.load_time_s:
                idx.append(i)
                sched.append(replace(st, arrive_s=now + cfg.load_time_s))
            continue
        if st.depart_s < now + cfg.load_time_s:
            continue
        if sched and st.arrive_s < sched[-1].depart_s:
            continue
        idx.append(i)
        sched.append(st)
    if not sched:
        return DepotPlan(rejected=[d.delivery_id for d in pending], finish_s=INF)
    over = {'start_location': here, 'start_time_s': now}
    if time_limit_s is not None:
        over['time_limit_s'] = time_limit_s
    sub_cfg = CarrierConfig(**{**cfg.__dict__, **over})
    sub = MobileDepotPlanner(sched, sub_cfg, planner._d, planner.locations)
    plan = sub.plan(pending, pinned)
    for t in plan.tours:
        t.depot_stop = idx[t.depot_stop]
    if plan.final_depot_stop is not None:
        plan.final_depot_stop = idx[plan.final_depot_stop]
    return plan


@dataclass
class TopUpCheck:
    """Result of :func:`check_top_up`: carry on, or reload on the way."""

    reload: bool
    continue_finish_s: float            # deliver what is on board, then reload as usual
    reload_finish_s: float              # go to the depot now, top up, deliver both
    continue_order: List[Delivery] = field(default_factory=list)   # on-board order
    plan: Optional[DepotPlan] = None    # the reload plan (first tour = on board + extra)
    extra: List[str] = field(default_factory=list)   # parcels taken at the top-up

    @property
    def gain_s(self) -> float:
        return self.continue_finish_s - self.reload_finish_s


def _score(plan: DepotPlan) -> Tuple[int, float, float]:
    return (len(plan.rejected), plan.finish_s, plan.wait_s)


def check_top_up(planner: MobileDepotPlanner, on_board: Sequence[Delivery],
                 at_depot: Sequence[Delivery], here: str, now: float,
                 min_gain_s: float = 5.0, time_limit_s: float = 0.3) -> TopUpCheck:
    """
    Decide whether reloading *before* the carrier is empty pays off (en-route top-up).

    The carrier is at ``here`` at mission time ``now`` with ``on_board`` parcels left;
    ``at_depot`` parcels wait on the depot.  Two ways on:

    * **continue**: deliver everything on board (best order), then plan the depot parcels
      from where the last one was handed over (tours start with a reload, as usual);
    * **top up**: drive to a depot stop now, take extra parcels up to the capacity and
      deliver them together with the ones on board; the rest as usual.

    Both are planned from scratch with the current distances.  Top up wins when it
    finishes all parcels at least ``min_gain_s`` earlier (or serves more of them); the
    margin keeps the carrier from turning back for a gain smaller than the estimate's
    error.  The returned ``plan`` is the top-up plan.
    """
    on_board = list(on_board)
    sub_cfg = CarrierConfig(**{**planner.cfg.__dict__, 'start_location': here,
                               'start_time_s': now, 'time_limit_s': time_limit_s})
    sub = MobileDepotPlanner(planner.schedule, sub_cfg, planner._d, planner.locations)

    # continue: on-board parcels first, every possible last stop
    best = None
    locs = tuple(d.location for d in on_board)
    if on_board:
        ends = [(locs[j], dur, order) for j, (dur, _, order) in sub._path(here, locs).items()]
    else:
        ends = [(here, 0.0, ())]
    for end, dur, order in ends:
        rest = (replan_from(planner, at_depot, end, now + dur, time_limit_s=time_limit_s)
                if at_depot else DepotPlan(finish_s=now + dur))
        score = _score(rest)
        if best is None or score < best[0]:
            best = (score, [on_board[k] for k in order])
    (c_rej, c_fin, _), c_order = best
    if not on_board or not at_depot:
        return TopUpCheck(False, c_fin, INF, c_order)

    # top up now: on-board parcels pinned to the first tour
    plan = replan_from(planner, list(on_board) + list(at_depot), here, now,
                       pinned=[d.delivery_id for d in on_board], time_limit_s=time_limit_s)
    r_rej, r_fin, _ = _score(plan)
    extra = []
    if plan.tours:
        ob = {d.delivery_id for d in on_board}
        extra = [d.delivery_id for d in plan.tours[0].deliveries if d.delivery_id not in ob]
    reload = bool(extra) and plan.feasible and (
        r_rej < c_rej or (r_rej == c_rej and r_fin < c_fin - min_gain_s))
    return TopUpCheck(reload, c_fin, r_fin, c_order, plan, extra)


@dataclass
class SimResult:
    """Outcome of :func:`simulate` (one carrier, depot exactly on its schedule)."""

    finish_s: float = 0.0
    delivered: Dict[str, float] = field(default_factory=dict)   # id -> hand-over time
    missed: List[str] = field(default_factory=list)
    depot_wait_s: float = 0.0           # carrier waits at the rendezvous for the depot
    idle_s: float = 0.0                 # carrier has nothing to do (no parcel waiting)
    distance_m: float = 0.0
    reloads: int = 0
    top_ups: int = 0                    # reloads with parcels still on board
    log: List[str] = field(default_factory=list)


def simulate(planner: MobileDepotPlanner, parcels: Sequence[Tuple[float, Delivery]],
             top_up: bool = True, min_gain_s: float = 5.0,
             time_limit_s: float = 0.3) -> SimResult:
    """
    Offline run of the manager's decision logic (dynamic mode) with ideal driving.

    ``parcels`` = ``[(release_s, Delivery)]``: when each parcel appears on the depot (all
    0 = the static case).  The carrier replans every waiting parcel when it sets out for
    the depot and again when it reloads; with ``top_up`` it also asks
    :func:`check_top_up` after every hand-over that leaves parcels on board.
    """
    cfg = planner.cfg
    future = sorted(parcels, key=lambda p: p[0])
    res = SimResult()
    t, here = cfg.start_time_s, cfg.start_location
    pending: List[Delivery] = []        # released, not delivered
    on_board: List[Delivery] = []

    def release():
        while future and future[0][0] <= t + 1e-9:
            pending.append(future.pop(0)[1])

    def drive(to: str):
        nonlocal t, here
        res.distance_m += planner._dist(here, to)
        t += planner._travel(here, to)
        here = to

    def reload(plan: DepotPlan) -> bool:
        """Drive to the first tour's rendezvous, replan there, load. False = missed."""
        nonlocal t, on_board
        tour = plan.tours[0]
        stop = planner.schedule[tour.depot_stop]
        drive(stop.location)
        load_start = max(t, stop.arrive_s)
        if load_start + cfg.load_time_s > stop.depart_s + 1e-9:
            return False
        res.depot_wait_s += load_start - t
        t = load_start
        release()
        ob = [d.delivery_id for d in on_board]
        at = replan_from(planner, pending, here, t, loading_at=tour.depot_stop, pinned=ob,
                         time_limit_s=time_limit_s)
        if not at.tours:
            return False
        res.reloads += 1
        res.top_ups += bool(ob)
        t += cfg.load_time_s
        on_board = list(at.tours[0].deliveries)
        res.log.append(f'{t:7.1f}s load at {here}: {[d.delivery_id for d in on_board]}'
                       + (f' (top-up, {len(ob)} on board)' if ob else ''))
        return True

    release()
    while pending or future or on_board:
        release()
        if not on_board:
            if not pending:
                res.idle_s += future[0][0] - t
                t = future[0][0]
                continue
            plan = replan_from(planner, pending, here, t, time_limit_s=time_limit_s)
            if not plan.tours or not reload(plan):
                res.missed += [d.delivery_id for d in pending]
                pending.clear()
                break
        d = on_board.pop(0)
        drive(d.location)
        t += cfg.unload_time_s
        res.delivered[d.delivery_id] = t
        pending = [p for p in pending if p.delivery_id != d.delivery_id]
        release()
        if on_board and top_up:
            ob = {x.delivery_id for x in on_board}
            chk = check_top_up(planner, on_board, [p for p in pending if p.delivery_id not in ob],
                               here, t, min_gain_s, time_limit_s)
            if chk.reload and reload(chk.plan):
                continue
            on_board = chk.continue_order
    res.finish_s = t
    return res


def build_planner(mission: dict, layout: dict, matrix: Optional[dict] = None,
                  **overrides) -> Tuple[MobileDepotPlanner, List[Delivery]]:
    """Planner + deliveries from a mission YAML, campus_layout.yaml and optional matrix."""
    from .planning import euclidean, load_locations
    locations = load_locations(layout)
    schedule, deliveries, carrier = load_config(mission)
    carrier.setdefault('capacity', 3)
    carrier.setdefault('speed_mps', 0.8)
    carrier.setdefault('start_location', schedule[0].location)
    carrier.update(overrides)
    dist = euclidean(locations)
    if matrix is not None:      # the same dict object: live updates reach the planner
        dist = matrix_distance(matrix, fallback=dist)
    planner = MobileDepotPlanner(schedule, CarrierConfig(**carrier), dist, locations)
    for s in schedule:
        if locations[s.location].narrow_only:
            raise ValueError(f'depot stop {s.location} is narrow_only (heavy cannot go there)')
    rnd = mission.get('random_deliveries') or {}
    if int(rnd.get('count', 0)) > 0:
        # Görev 4: delivery points drawn at random from the named campus places
        gen = ParcelGenerator(rnd.get('candidates') or delivery_candidates(layout),
                              rnd.get('seed'), prefix='R')
        deliveries = deliveries + gen.make(int(rnd['count']))
    return planner, deliveries


def main(argv=None):
    """``ros2 run campus_delivery_tasks plan_depot [mission.yaml] [--matrix m.yaml]``."""
    import argparse
    import os

    import yaml

    ap = argparse.ArgumentParser(description='Plan moving-depot delivery tours (offline).')
    ap.add_argument('mission', nargs='?', default='')
    ap.add_argument('--layout', default='')
    ap.add_argument('--matrix', default='', help='distance matrix YAML {a: {b: metres}}')
    ap.add_argument('--capacity', type=int, default=None)
    args = ap.parse_args(argv)
    if not args.mission or not args.layout:
        from ament_index_python.packages import get_package_share_directory
        if not args.mission:
            args.mission = os.path.join(get_package_share_directory('campus_delivery_tasks'),
                                        'config', 'mobile_depot.yaml')
        if not args.layout:
            args.layout = os.path.join(get_package_share_directory('campus_delivery_gazebo'),
                                       'config', 'campus_layout.yaml')
    with open(args.mission) as f:
        mission = yaml.safe_load(f)
    with open(args.layout) as f:
        layout = yaml.safe_load(f)
    matrix = None
    if args.matrix:
        with open(args.matrix) as f:
            matrix = yaml.safe_load(f)
    overrides = {} if args.capacity is None else {'capacity': args.capacity}
    planner, deliveries = build_planner(mission, layout, matrix, **overrides)
    print(describe(planner.plan(deliveries)))


if __name__ == '__main__':
    main()
