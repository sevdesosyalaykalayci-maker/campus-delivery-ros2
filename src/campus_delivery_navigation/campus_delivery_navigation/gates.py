"""
Narrow gates: straight crossings for plan_executor (ROS-free).

Problem (known issue 18): agile passed the 0.80 m garden gate and the 0.84 m corridor gate
only in about half of the runs.  Sim test 2026-12-18 (AMCL error < 0.07 m, so not a
localization problem): agile got stuck IN the gate, 0.13 m off its axis and turned 20-30 deg,
RPP "collision ahead" (free margin per side is only 0.155 m).  It entered or left the gate
diagonally because its path turned right before / after the gate.  With one pose in front of
the gate only, entering improved (3/4) but leaving failed every time (0/3).

Fix: every crossing of a gate is driven as a straight line between two poses on the gate's
axis, both facing the direction of travel:
    near pose  ``dist`` m before the gate  ->  far pose  ``dist`` m behind it
plan_executor inserts such a pair
  - around a stop behind a gate (campus_layout.yaml ``narrow_only``): in before the stop,
    out after it (unless it is the last stop);
  - on any leg whose straight line crosses a gate's fence (e.g. the corridor gate, a
    shortcut that no stop belongs to), only for robots whose footprint fits the gate.

Gates are read from campus_layout.yaml ``walls`` (Task 1) the same way campus_markers.py does
it: an enclosure gate is the gap between wall segments ``<yard>_<side>1`` and ``<yard>_<side>2``
(wall row = [x1, y1, x2, y2, thickness, height]); the fence is wall 1 + gap + wall 2.
"""
from dataclasses import dataclass
import math
import re
from typing import Dict, List, Optional, Sequence, Tuple

Pose2D = Tuple[float, float, float]
Point = Tuple[float, float]


@dataclass(frozen=True)
class Gate:
    name: str
    center: Point
    normal: Point          # unit vector across the gate (sign arbitrary)
    gap: float             # clear width (m)
    fence: Tuple[Point, Point] = ((0.0, 0.0), (0.0, 0.0))   # whole fence line, both walls


def gates_from_walls(walls: Dict[str, Sequence[float]]) -> List[Gate]:
    """Return every enclosure gate (<yard>_<side>1 / 2 wall pair) in campus_layout.yaml walls."""
    out = []
    for name, w1 in walls.items():
        m = re.fullmatch(r'(.+_[pm][xy])1', name)
        if not m or f'{m.group(1)}2' not in walls:
            continue
        w2 = walls[f'{m.group(1)}2']
        a, b = (float(w1[2]), float(w1[3])), (float(w2[0]), float(w2[1]))
        length = math.dist(a, b)
        if length <= 0.0:
            continue
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        fence = ((float(w1[0]), float(w1[1])), (float(w2[2]), float(w2[3])))
        out.append(Gate(m.group(1).rsplit('_', 1)[0], ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2),
                        (-uy, ux), length - float(w1[4]), fence))
    return out


def nearest_gate(point: Point, gates: Sequence[Gate], max_dist: float) -> Optional[Gate]:
    """Return the gate closest to ``point`` if it is within ``max_dist``, else None."""
    best = min(gates, key=lambda g: math.dist(g.center, point), default=None)
    if best is None or math.dist(best.center, point) > max_dist:
        return None
    return best


def side(gate: Gate, point: Point) -> float:
    """Return the signed distance of ``point`` from the gate line along ``gate.normal``."""
    return (point[0] - gate.center[0]) * gate.normal[0] + \
        (point[1] - gate.center[1]) * gate.normal[1]


def crossing_poses(gate: Gate, toward: Point, dist: float) -> Tuple[Pose2D, Pose2D]:
    """
    Return (near pose, far pose) for driving straight through ``gate`` toward ``toward``.

    Both lie on the gate's axis, ``dist`` before and behind the gate, and face the far side.
    """
    nx, ny = gate.normal
    if side(gate, toward) < 0.0:
        nx, ny = -nx, -ny                       # normal now points to the far side
    cx, cy = gate.center
    yaw = math.atan2(ny, nx)
    return (cx - dist * nx, cy - dist * ny, yaw), (cx + dist * nx, cy + dist * ny, yaw)


def segments_cross(p: Point, q: Point, a: Point, b: Point) -> bool:
    """Return True if segment p-q properly crosses segment a-b."""
    def orient(u, v, w):
        return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    d1, d2 = orient(a, b, p), orient(a, b, q)
    d3, d4 = orient(p, q, a), orient(p, q, b)
    return d1 * d2 < 0.0 and d3 * d4 < 0.0


def crossed_gate(p: Point, q: Point, gates: Sequence[Gate]) -> Optional[Gate]:
    """Return the gate whose fence the line p -> q crosses first (None if no fence is hit)."""
    hits = [g for g in gates if segments_cross(p, q, *g.fence)]
    return min(hits, key=lambda g: math.dist(p, g.center), default=None)


def stop_gates(layout: dict, max_gate_dist: float = 6.0) -> Dict[str, Gate]:
    """
    Return location name -> its gate, for every ``narrow_only`` location with a gate nearby.

    A narrow_only location without a gate within ``max_gate_dist`` gets none (the planner
    still finds the way, only without the straight crossing).
    """
    gates = gates_from_walls(layout.get('walls', {}) or {})
    out = {}
    for name, entry in (layout.get('locations', {}) or {}).items():
        if not entry.get('narrow_only'):
            continue
        pose = entry['pose']
        gate = nearest_gate((pose[0], pose[1]), gates, max_gate_dist)
        if gate is not None:
            out[name] = gate
    return out


def path_gate_crossing(path: Sequence[Point], gates: Sequence[Gate], robot: Point,
                       near: float = 0.4, min_dist: float = 2.5
                       ) -> Optional[Tuple[Gate, Point]]:
    """
    Return (gate, a point behind it) for the first gate the planned ``path`` goes through.

    Catches gates that the straight line between two stops does not cut (full demo run
    2026-12-18: the planner sent agile from the cafe through the corridor gate on its way to
    albert_long_hall; with no straight crossing it got stuck in the gate).  A gate counts if
    the path passes within ``near`` of its centre, the robot is on the other side and still
    at least ``min_dist`` away (else it is already in the crossing).
    """
    for k, p in enumerate(path):
        for g in gates:
            if math.dist(p, g.center) >= near:
                continue
            behind = next((q for q in path[k:] if abs(side(g, q)) > 0.5), None)
            if behind is None or side(g, behind) * side(g, robot) >= 0.0:
                continue
            if math.dist(robot, g.center) < min_dist:
                continue
            return g, behind
    return None
