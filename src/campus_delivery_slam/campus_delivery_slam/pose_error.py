"""
2D pose error between an estimated and a true pose (ROS-independent).

Both poses are (x, y, yaw) in the same frame (here ``map``).  The error is reported

* in the map frame:   dx = x_est - x_true,  dy = y_est - y_true,  e_xy = hypot(dx, dy)
* in the TRUE robot frame (rotate (dx, dy) by -yaw_true):
      along = forward error (+ = estimate is ahead of the robot)
      cross = lateral error (+ = estimate is to the robot's left)
  so that, e.g., the lateral drift of a skid-steer robot shows up in ``cross``.
* yaw:  e_yaw = wrap(yaw_est - yaw_true) in [-pi, pi)

Reference: absolute (trajectory) error as used to evaluate SLAM / localization, see
Thrun, Burgard, Fox, Probabilistic Robotics (2005), ch. 7; frame rotation as in
Siegwart et al., Introduction to Autonomous Mobile Robots, 2nd ed., sec. 3.2.1.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

Pose2D = Tuple[float, float, float]   # x [m], y [m], yaw [rad]


def wrap_angle(a: float) -> float:
    """Return ``a`` wrapped to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class PoseError:
    dx: float       # map frame [m]
    dy: float       # map frame [m]
    along: float    # true robot frame, forward [m]
    cross: float    # true robot frame, left [m]
    xy: float       # Euclidean position error [m]
    yaw: float      # heading error [rad], wrapped


def pose_error(est: Pose2D, true: Pose2D) -> PoseError:
    """Return the error of pose ``est`` with respect to pose ``true``."""
    dx, dy = est[0] - true[0], est[1] - true[1]
    c, s = math.cos(true[2]), math.sin(true[2])
    along, cross = c * dx + s * dy, -s * dx + c * dy     # R(-yaw_true) * (dx, dy)
    return PoseError(dx, dy, along, cross, math.hypot(dx, dy), wrap_angle(est[2] - true[2]))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw (rotation about z) of a unit quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class ErrorStats:
    """Running statistics of a scalar error: count, mean |e|, RMSE, max |e|."""

    def __init__(self):
        self.n = 0
        self._sum_abs = 0.0
        self._sum_sq = 0.0
        self.max = 0.0

    def add(self, e: float) -> None:
        self.n += 1
        self._sum_abs += abs(e)
        self._sum_sq += e * e
        self.max = max(self.max, abs(e))

    @property
    def mean(self) -> float:
        return self._sum_abs / self.n if self.n else math.nan

    @property
    def rmse(self) -> float:
        return math.sqrt(self._sum_sq / self.n) if self.n else math.nan
