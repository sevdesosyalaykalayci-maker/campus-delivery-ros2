"""
Plan mapping tours from the world plan (campus_layout.yaml).

A new world then needs no hand-picked waypoints (Görev 2).  Output has the format of
config/mapping_tour.yaml.

Steps, on a 0.1 m grid of the walled area:
1. Reachability per robot: a cell is passable if its distance to the nearest obstacle is larger
   than the robot's half width (Nav2 footprint in robots.yaml). Flood fill from the spawn gives
   the cells the robot can reach; heavy (0.435 m) does not fit through the 0.80 m garden gate,
   agile (0.245 m) does.
2. Candidates: cells on a ``spacing`` m lattice with >= ``clearance`` m to every obstacle (safe
   for Nav2), inside the robot's reachable area.
3. Visibility: from each candidate, 2D rays up to the robot's LiDAR range; an obstacle outline
   cell is "seen" if a ray hits it first.
4. Assignment: outline cells reachable only by one robot (the garden for agile) are that robot's;
   the rest is split at ``split_x`` (heavy west, agile east, as in the hand-made tour).
5. Greedy set cover (Chvátal 1979: ln(n)-approximation of the NP-hard minimum set cover): add
   the candidate that sees most still-unseen outline cells of the robot's part until
   ``coverage`` of them are seen.  This is the "art gallery" view of mapping: every surface must
   be seen once from a short enough distance.
6. Order: closed tour from the spawn back to it (ending at the start helps SLAM close the loop),
   nearest neighbour + 2-opt on geodesic (around obstacles) distances from a BFS on the grid.
"""
from collections import deque
from dataclasses import dataclass
import math

from campus_delivery_slam.map_metrics import GridInfo, outline, reference_occupancy
import numpy as np
from scipy import ndimage


@dataclass
class TourPlan:
    points: dict          # ns -> [(x, y), ...] ordered tour, without the spawn point
    coverage: dict        # ns -> share of the robot's outline cells seen by its points
    info: GridInfo
    occ: np.ndarray       # filled obstacles
    seen: dict            # ns -> bool grid of outline cells seen


def _walled_grid(layout, res):
    b = layout['boundary']
    info = GridInfo(res, (b['x_min'], b['y_min']),
                    (int(round((b['y_max'] - b['y_min']) / res)),
                     int(round((b['x_max'] - b['x_min']) / res))))
    return info, reference_occupancy(layout, info)


def _cell(info, x, y):
    return (int((y - info.origin[1]) / info.resolution),
            int((x - info.origin[0]) / info.resolution))


def _xy(info, i, j):
    return (info.origin[0] + (j + 0.5) * info.resolution,
            info.origin[1] + (i + 0.5) * info.resolution)


def _bfs(passable, start):
    """Return 4-connected BFS step counts from ``start`` (-1 = unreachable)."""
    dist = np.full(passable.shape, -1, np.int32)
    if not passable[start]:
        return dist
    dist[start] = 0
    q = deque([start])
    rows, cols = passable.shape
    while q:
        i, j = q.popleft()
        d = dist[i, j] + 1
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < rows and 0 <= b < cols and passable[a, b] and dist[a, b] < 0:
                dist[a, b] = d
                q.append((a, b))
    return dist


def _visible(occ, edge, start, max_range, res, n_rays=720, smear=0.3):
    """
    Return flat indices of the outline cells seen from ``start``: first obstacle on each ray.

    Rays 0.5 deg apart are 17 cm apart at 20 m, so a ray hit also marks the outline cells
    within ``smear`` m of it (a LiDAR beam has width; SLAM fills such gaps too).
    Only a window around the hits is dilated and only indices are kept, so a large world (the
    real-scale campus: 10 M cells, thousands of candidates) needs no full grid per candidate.
    """
    steps = np.arange(1, int(max_range / (0.5 * res))) * 0.5     # half-cell steps
    ang = np.linspace(0, 2 * math.pi, n_rays, endpoint=False)
    ii = np.rint(start[0] + np.outer(np.sin(ang), steps)).astype(int)
    jj = np.rint(start[1] + np.outer(np.cos(ang), steps)).astype(int)
    inside = (ii >= 0) & (ii < occ.shape[0]) & (jj >= 0) & (jj < occ.shape[1])
    ii, jj = np.clip(ii, 0, occ.shape[0] - 1), np.clip(jj, 0, occ.shape[1] - 1)
    hit = occ[ii, jj] & inside
    first = np.argmax(hit, axis=1)
    rays = hit[np.arange(n_rays), first]
    hi, hj = ii[rays, first[rays]], jj[rays, first[rays]]
    k = max(1, int(round(smear / res)))
    if hi.size == 0:
        return np.zeros(0, np.int64)
    i0, j0 = max(hi.min() - k - 1, 0), max(hj.min() - k - 1, 0)
    i1, j1 = min(hi.max() + k + 2, occ.shape[0]), min(hj.max() + k + 2, occ.shape[1])
    seen = np.zeros((i1 - i0, j1 - j0), bool)
    seen[hi - i0, hj - j0] = True
    seen = ndimage.binary_dilation(seen, iterations=k) & edge[i0:i1, j0:j1]
    li, lj = np.nonzero(seen)
    return (li + i0).astype(np.int64) * occ.shape[1] + (lj + j0)


def _order(dist_fn, n):
    """Return a closed tour over nodes 0..n-1 from 0: nearest neighbour, then 2-opt."""
    D = np.array([[dist_fn(a, b) for b in range(n)] for a in range(n)], float)
    tour, left = [0], set(range(1, n))
    while left:
        nxt = min(left, key=lambda k: D[tour[-1], k])
        tour.append(nxt)
        left.remove(nxt)
    tour.append(0)
    improved = True
    while improved:
        improved = False
        for a in range(1, len(tour) - 2):
            for b in range(a + 1, len(tour) - 1):
                old = D[tour[a - 1], tour[a]] + D[tour[b], tour[b + 1]]
                new = D[tour[a - 1], tour[b]] + D[tour[a], tour[b + 1]]
                if new < old - 1e-9:
                    tour[a:b + 1] = reversed(tour[a:b + 1])
                    improved = True
    return tour[1:-1]


def _coarse(passable, f):
    """Return a grid f times coarser: a block is passable if any of its cells is."""
    r, c = (passable.shape[0] // f) * f, (passable.shape[1] // f) * f
    return passable[:r, :c].reshape(r // f, f, c // f, f).any(axis=(1, 3))


def plan_tours(layout, robots=('heavy', 'agile'), res=0.1, spacing=3.0, clearance=1.5,
               coverage=0.9, split_x=None, max_points=20, order_cell=0.5,
               half_width=None, laser_range=None, reach_margin=0.0):
    """
    Return one planned mapping tour per robot (see module docstring).

    ``half_width`` / ``laser_range``: {ns: m}; by default read with robot_specs (Nav2 footprint
    in robots.yaml, LiDAR range in the URDF).  ``reach_margin`` [m]: a gap counts as passable
    only if it is wider than 2 * (half_width + reach_margin); Nav2 does not get a robot through
    a gap just one footprint wide (agile, 2026-12-19: tour points behind ~0.5 m gaps).
    """
    if half_width is None or laser_range is None:
        from campus_delivery_slam import robot_specs
        half_width = half_width or {ns: robot_specs.footprint_half_width(ns) for ns in robots}
        laser_range = laser_range or {ns: robot_specs.laser_range(ns) for ns in robots}
    info, occ = _walled_grid(layout, res)
    edge = outline(occ)
    d_obs = ndimage.distance_transform_edt(~occ) * res
    b = layout['boundary']
    split_x = (b['x_min'] + b['x_max']) / 2 if split_x is None else split_x
    X, _ = info.cell_centres()

    reach = {}
    for ns in robots:
        sx, sy, _ = layout['robots'][ns]['spawn']
        start = _cell(info, sx, sy)
        passable = d_obs > half_width[ns] + reach_margin
        labels, _ = ndimage.label(passable)         # 4-connected, as _bfs
        reach[ns] = (labels == labels[start]) if passable[start] else np.zeros(occ.shape, bool)
    # an outline cell belongs to the robots that can get within 1 m of it
    near = {ns: ndimage.binary_dilation(reach[ns], iterations=int(1.0 / res)) for ns in robots}
    target = {}
    for ns in robots:
        others_near = np.zeros(occ.shape, bool)
        for o in robots:
            if o != ns:
                others_near |= near[o]
        only_me = edge & near[ns] & ~others_near
        side = (X < split_x) if ns == robots[0] else (X >= split_x)
        target[ns] = only_me | (edge & near[ns] & others_near & side)

    k = max(1, int(round(spacing / res)))
    lattice = np.zeros(occ.shape, bool)
    lattice[k // 2::k, k // 2::k] = True
    plan_points, plan_cov, plan_seen = {}, {}, {}
    for ns in robots:
        cand = np.argwhere(lattice & reach[ns] & (d_obs >= clearance))
        tgt = target[ns].ravel()
        views = []                                  # flat indices of the target cells seen
        for c in cand:
            v = _visible(occ, edge, tuple(c), laser_range[ns], res)
            views.append(v[tgt[v]])
        total = int(tgt.sum())
        seen = np.zeros(tgt.size, bool)
        chosen = []
        while total and seen.sum() < coverage * total and len(chosen) < max_points:
            gains = [int(v.size - np.count_nonzero(seen[v])) for v in views]
            best = int(np.argmax(gains))
            if gains[best] == 0:
                break
            chosen.append(tuple(cand[best]))
            seen[views[best]] = True
        seen = seen.reshape(occ.shape)
        sx, sy, _ = layout['robots'][ns]['spawn']
        nodes = [_cell(info, sx, sy)] + chosen
        # geodesic distances for the ordering on a coarser grid (only the order depends on them)
        f = max(1, int(round(order_cell / res)))
        passable = _coarse(reach[ns], f)
        cn = [(min(i // f, passable.shape[0] - 1), min(j // f, passable.shape[1] - 1))
              for i, j in nodes]
        bfs = [_bfs(passable, nd) for nd in cn]

        def dist(a, b, bfs=bfs, cn=cn):
            d = bfs[a][cn[b]]
            return float(d) if d >= 0 else 1e9
        order = _order(dist, len(nodes)) if len(nodes) > 2 else list(range(1, len(nodes)))
        plan_points[ns] = [tuple(round(v, 1) for v in _xy(info, *nodes[i])) for i in order]
        plan_cov[ns] = float(seen.sum()) / total if total else float('nan')
        plan_seen[ns] = seen
    return TourPlan(plan_points, plan_cov, info, occ, plan_seen)
