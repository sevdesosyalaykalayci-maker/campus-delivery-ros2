"""
Merge occupancy grids whose poses in the global ``map`` frame are known (ROS-independent).

Each robot runs its own SLAM; its map frame ``<ns>/map`` starts at the robot's spawn
pose, so ``map -> <ns>/map`` is a known rigid transform (x, y, yaw).  For every cell of
the fixed global grid we look up the corresponding cell of each robot map (inverse
mapping, vectorised with numpy) and combine with the rule

    occupied  >  free  >  unknown

Values follow nav_msgs/OccupancyGrid: -1 unknown, 0..100 occupancy probability.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


@dataclass
class GridSpec:
    """Geometry of an occupancy grid; origin is the pose of cell (0, 0)'s corner."""

    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0


@dataclass
class SourceMap:
    spec: GridSpec
    data: np.ndarray                 # shape (height, width), int8
    pose_in_global: tuple            # (x, y, yaw) of the source map frame in the global frame


class GridMerger:

    def __init__(self, target: GridSpec, occupied_threshold: int = 65, free_threshold: int = 25):
        self.target = target
        self.occ_th = occupied_threshold
        self.free_th = free_threshold
        # global coordinates of every target cell centre (computed once)
        ix = np.arange(target.width, dtype=np.float32)
        iy = np.arange(target.height, dtype=np.float32)
        gx, gy = np.meshgrid((ix + 0.5) * target.resolution, (iy + 0.5) * target.resolution)
        c, s = math.cos(target.origin_yaw), math.sin(target.origin_yaw)
        self._wx = (target.origin_x + c * gx - s * gy).astype(np.float32)
        self._wy = (target.origin_y + s * gx + c * gy).astype(np.float32)

    def _sample(self, src: SourceMap) -> np.ndarray:
        """Resample one source map onto the target grid (UNKNOWN where it has no data)."""
        tx, ty, tyaw = src.pose_in_global
        # global -> source map frame
        c, s = math.cos(tyaw), math.sin(tyaw)
        dx, dy = self._wx - tx, self._wy - ty
        mx, my = c * dx + s * dy, -s * dx + c * dy
        # source map frame -> source grid indices
        sp = src.spec
        c2, s2 = math.cos(sp.origin_yaw), math.sin(sp.origin_yaw)
        ex, ey = mx - sp.origin_x, my - sp.origin_y
        gx, gy = c2 * ex + s2 * ey, -s2 * ex + c2 * ey
        col = np.floor(gx / sp.resolution).astype(np.int64)
        row = np.floor(gy / sp.resolution).astype(np.int64)
        valid = (col >= 0) & (col < sp.width) & (row >= 0) & (row < sp.height)
        out = np.full(self._wx.shape, UNKNOWN, dtype=np.int8)
        out[valid] = src.data[row[valid], col[valid]]
        return out

    def mark_box(self, mask: np.ndarray, x: float, y: float, yaw: float,
                 length: float, width: float) -> None:
        """Set ``mask`` True for target cells whose centre lies inside an oriented rectangle."""
        t = self.target
        half = 0.5 * math.hypot(length, width)
        cx0 = (x - t.origin_x) / t.resolution
        cy0 = (y - t.origin_y) / t.resolution
        r = half / t.resolution
        c0, c1 = max(int(cx0 - r) - 1, 0), min(int(cx0 + r) + 2, t.width)
        r0, r1 = max(int(cy0 - r) - 1, 0), min(int(cy0 + r) + 2, t.height)
        if c0 >= c1 or r0 >= r1:
            return
        # world coordinates of the window's cell centres (target grid assumed axis aligned)
        wx = self._wx[r0:r1, c0:c1] - x
        wy = self._wy[r0:r1, c0:c1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * wx + s * wy, -s * wx + c * wy
        mask[r0:r1, c0:c1] |= (np.abs(lx) <= length / 2) & (np.abs(ly) <= width / 2)

    def merge(self, sources: Sequence[Optional[SourceMap]],
              force_free: Optional[np.ndarray] = None) -> np.ndarray:
        """
        Combine the source maps; cells set in ``force_free`` are written as FREE.

        ``force_free`` is used for the area covered by the robots' bodies: a robot is seen
        as an obstacle by the other robot's SLAM, but a place a robot has stood on is
        traversable.
        """
        merged = np.full(self._wx.shape, UNKNOWN, dtype=np.int8)
        any_free = np.zeros(self._wx.shape, dtype=bool)
        any_occ = np.zeros(self._wx.shape, dtype=bool)
        for src in sources:
            if src is None:
                continue
            v = self._sample(src)
            any_occ |= v >= self.occ_th
            any_free |= (v >= 0) & (v <= self.free_th)
        merged[any_free] = FREE
        merged[any_occ] = OCCUPIED
        if force_free is not None:
            merged[force_free] = FREE
        return merged
