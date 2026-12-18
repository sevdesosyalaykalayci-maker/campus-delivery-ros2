"""
Narrow gates: straight approach poses for stops behind a gate (ROS-free, used by plan_executor).

Problem (known issue 18, 2026-12-18): agile passed the 0.80 m garden gate only in half of the
runs.  It came at the gate diagonally; with the AMCL side error (0.15-0.2 m) about as large as
the free margin per side (0.155 m) RPP then saw "collision ahead" at the gate mouth.

Fix: for a stop that is only reachable through a gate (campus_layout.yaml ``narrow_only``),
plan_executor inserts two extra waypoints:
    outside pose  ``approach_dist`` in front of the gate, facing it  -> before the stop
    inside pose   ``approach_dist`` behind the gate, facing out      -> after the stop
The robot stops square to the gate, then drives the last 2 * approach_dist m straight through
it (no diagonal entry, footprint length does not count), slowly because of the gate speed zone
(speed_zones.yaml).

Gates are read from campus_layout.yaml ``walls`` (Task 1) the same way campus_markers.py does
it: an enclosure gate is the gap between wall segments ``<yard>_<side>1`` and ``<yard>_<side>2``
(wall row = [x1, y1, x2, y2, thickness, height]).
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
        out.append(Gate(m.group(1).rsplit('_', 1)[0], ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2),
                        (-uy, ux), length - float(w1[4])))
    return out


def nearest_gate(point: Point, gates: Sequence[Gate], max_dist: float) -> Optional[Gate]:
    """Return the gate closest to ``point`` if it is within ``max_dist``, else None."""
    best = min(gates, key=lambda g: math.dist(g.center, point), default=None)
    if best is None or math.dist(best.center, point) > max_dist:
        return None
    return best


def approach_poses(gate: Gate, inside: Point, dist: float) -> Tuple[Pose2D, Pose2D]:
    """
    (outside pose facing the gate, inside pose facing out of it).

    ``inside`` is any point on the far side of the gate (the stop); it fixes which side of
    the gate is "in".
    """
    nx, ny = gate.normal
    cx, cy = gate.center
    if (inside[0] - cx) * nx + (inside[1] - cy) * ny < 0.0:
        nx, ny = -nx, -ny                       # normal now points inside
    yaw_in = math.atan2(ny, nx)
    yaw_out = math.atan2(-ny, -nx)
    return ((cx - dist * nx, cy - dist * ny, yaw_in),
            (cx + dist * nx, cy + dist * ny, yaw_out))


def gate_approaches(layout: dict, dist: float = 1.5,
                    max_gate_dist: float = 6.0) -> Dict[str, Tuple[Pose2D, Pose2D]]:
    """
    Location name -> (outside pose, inside pose) for every ``narrow_only`` location.

    A narrow_only location without a gate within ``max_gate_dist`` gets none (the planner
    still finds the way, only without the straight approach).
    """
    gates = gates_from_walls(layout.get('walls', {}) or {})
    out = {}
    for name, entry in (layout.get('locations', {}) or {}).items():
        if not entry.get('narrow_only'):
            continue
        pose = entry['pose']
        gate = nearest_gate((pose[0], pose[1]), gates, max_gate_dist)
        if gate is not None:
            out[name] = approach_poses(gate, (pose[0], pose[1]), dist)
    return out
