"""
Map quality metrics: compare a SLAM occupancy grid with the ground-truth world (Görev 2).

The world is generated from ``campus_layout.yaml`` (see campus_delivery_gazebo/scripts/
generate_world.py), so the true obstacles are known exactly.  Pipeline:

1. ``reference_occupancy``: rasterize every obstacle footprint (buildings, walls, boundary,
   trees, benches) on the SAME grid as the SLAM map.
2. ``outline``: keep only the outline of the filled obstacles.  A 2D LiDAR only sees
   surfaces, so a correct SLAM map is occupied on the outline, not inside buildings.
3. ``compare``: tolerant IoU between map-occupied cells M and reference outline cells R.

    tp = |{m in M : dist(m, R) <= tol}|           occupied in the map and near a true surface
    fp = |M| - tp                                   occupied in the map, no surface nearby
    fn = |{r in R_seen : dist(r, M) > tol}|         seen true surface the map has missed
    IoU_tol = tp / (tp + fp + fn)                   (= Jaccard index when tol = 0)

R_seen: outline cells within ``tol`` of a known (free or occupied) map cell, so surfaces the
robots never looked at do not count as misses (``coverage`` reports how much was seen).
A plain cell-by-cell IoU drops to ~0 for a one-cell (5 cm) offset; the tolerance makes the
score measure map shape, the same idea as the boundary F-score in image segmentation
(Csurka et al., BMVC 2013).  ``mean_dist`` (mean distance of occupied map cells to the
nearest true surface, in m) is the easiest number to read: it is ~the map's offset.

Grid convention (nav_msgs/OccupancyGrid and map_server .yaml): cell (row i, col j) has its
centre at x = ox + (j + 0.5) * res, y = oy + (i + 0.5) * res, row 0 at the BOTTOM (y = oy).
A .pgm image stores row 0 at the TOP, so ``load_map`` flips it.
"""
from dataclasses import dataclass
import math
import os

import numpy as np
from scipy import ndimage
import yaml

OCC, FREE, UNKNOWN = 100, 0, -1   # nav_msgs/OccupancyGrid values


@dataclass(frozen=True)
class GridInfo:
    resolution: float          # m / cell
    origin: tuple              # (x, y) of the lower-left corner of cell (0, 0) [m]
    shape: tuple               # (rows, cols)

    def cell_centres(self):
        rows, cols = self.shape
        xs = self.origin[0] + (np.arange(cols) + 0.5) * self.resolution
        ys = self.origin[1] + (np.arange(rows) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)          # X[i, j], Y[i, j]


def load_map(yaml_path, offset=(0.0, 0.0), pad=1.0):
    """
    Read a map_server map (.yaml + .pgm) -> (grid int8 [-1, 0, 100], GridInfo).

    The grid gets ``pad`` m of unknown cells on every side: map_saver crops the map at the
    outermost seen cell, which can cut off the wall the robot saw (it is just outside).

    ``offset`` is added to the origin: a robot map saved in frame <ns>/map is moved to the
    world frame "map" with offset = robot spawn (x, y)  (spawn yaw is 0 in this project).
    """
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img = _read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
    if meta.get('negate', 0):
        img = 255 - img
    p = (255.0 - img) / 255.0                       # map_server: occupancy probability
    grid = np.full(img.shape, UNKNOWN, np.int8)
    grid[p > meta['occupied_thresh']] = OCC
    grid[p < meta['free_thresh']] = FREE
    grid = np.flipud(grid)                          # image row 0 = top -> grid row 0 = bottom
    yaw = meta['origin'][2] if len(meta['origin']) > 2 else 0.0
    if abs(yaw) > 1e-6:
        raise ValueError('rotated map origins are not supported')
    res = float(meta['resolution'])
    k = int(math.ceil(pad / res))
    grid = np.pad(grid, k, constant_values=UNKNOWN)
    info = GridInfo(res, (meta['origin'][0] + offset[0] - k * res,
                          meta['origin'][1] + offset[1] - k * res), grid.shape)
    return grid, info


def _read_pgm(path):
    """Minimal binary (P5, 8 bit) PGM reader, so no imaging library is needed."""
    with open(path, 'rb') as f:
        data = f.read()
    fields, pos = [], 0
    while len(fields) < 4:                          # magic, width, height, maxval
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':               # comment line
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b'P5' or int(fields[3]) > 255:
        raise ValueError(f'{path}: only 8-bit binary PGM (P5) is supported')
    w, h = int(fields[1]), int(fields[2])
    return np.frombuffer(data[pos + 1:pos + 1 + w * h], np.uint8).reshape(h, w).astype(float)


def _box(X, Y, cx, cy, yaw, sx, sy):
    """
    Return cells whose centre lies in a (rotated) rectangle.

    Point in the box frame: [u; v] = R(-yaw) [x - cx; y - cy]; inside if |u| <= sx/2
    and |v| <= sy/2.
    """
    dx, dy = X - cx, Y - cy
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.abs(c * dx + s * dy) <= sx / 2) & (np.abs(-s * dx + c * dy) <= sy / 2)


def _window(info, cx, cy, hx, hy):
    """Row/column slices of the cells within hx, hy (+1 cell) of (cx, cy)."""
    res, (ox, oy) = info.resolution, info.origin
    rows, cols = info.shape
    j0 = max(0, int(math.floor((cx - hx - ox) / res)) - 1)
    j1 = min(cols, int(math.ceil((cx + hx - ox) / res)) + 1)
    i0 = max(0, int(math.floor((cy - hy - oy) / res)) - 1)
    i1 = min(rows, int(math.ceil((cy + hy - oy) / res)) + 1)
    return slice(i0, max(i0, i1)), slice(j0, max(j0, j1))


def reference_occupancy(layout, info, wall_thickness=0.3, tree_radius=0.25,
                        bench_size=(1.6, 0.5)):
    """
    Return filled footprints of every obstacle, same geometry as generate_world.py.

    Buildings are [cx, cy, size_x, size_y, height] or, rotated, [..., height, yaw].  Each
    obstacle is only evaluated on the cells around it (the real-scale campus has ~1000).
    """
    X, Y = info.cell_centres()
    occ = np.zeros(info.shape, bool)

    def fill_box(cx, cy, yaw, sx, sy):
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        win = _window(info, cx, cy, (c * sx + s * sy) / 2, (s * sx + c * sy) / 2)
        occ[win] |= _box(X[win], Y[win], cx, cy, yaw, sx, sy)

    b = layout['boundary']
    w, h = b['x_max'] - b['x_min'], b['y_max'] - b['y_min']
    cx, cy = (b['x_max'] + b['x_min']) / 2, (b['y_max'] + b['y_min']) / 2
    t = wall_thickness
    for args in [(cx, b['y_max'], 0, w, t), (cx, b['y_min'], 0, w, t),
                 (b['x_max'], cy, 0, t, h), (b['x_min'], cy, 0, t, h)]:
        fill_box(*args)
    for x, y, sx, sy, _, *yaw in layout.get('buildings', {}).values():
        fill_box(x, y, yaw[0] if yaw else 0.0, sx, sy)
    for x1, y1, x2, y2, th, _ in layout.get('walls', {}).values():
        fill_box((x1 + x2) / 2, (y1 + y2) / 2, math.atan2(y2 - y1, x2 - x1),
                 math.hypot(x2 - x1, y2 - y1) + th, th)
    for x, y in layout.get('trees') or []:
        win = _window(info, x, y, tree_radius, tree_radius)
        occ[win] |= np.hypot(X[win] - x, Y[win] - y) <= tree_radius
    for x, y, yaw in layout.get('benches') or []:
        fill_box(x, y, yaw, *bench_size)
    return occ


def outline(filled):
    """Return obstacle cells with at least one free 4-neighbour (filled minus its erosion)."""
    return filled & ~ndimage.binary_erosion(filled, border_value=1)


def reference_outline(layout, info, pad=1.0):
    """
    Return the outline of the true obstacles on the map's grid.

    Computed on a grid padded by ``pad`` m and then cropped, so an obstacle just outside
    the saved map (e.g. the boundary wall at the map's edge) still gets its outline.
    """
    k = int(math.ceil(pad / info.resolution))
    big = GridInfo(info.resolution,
                   (info.origin[0] - k * info.resolution, info.origin[1] - k * info.resolution),
                   (info.shape[0] + 2 * k, info.shape[1] + 2 * k))
    return outline(reference_occupancy(layout, big))[k:-k, k:-k]


def _dist_to(mask, res):
    """Distance [m] from every cell to the nearest True cell of ``mask`` (inf if none)."""
    if not mask.any():
        return np.full(mask.shape, np.inf)
    return ndimage.distance_transform_edt(~mask) * res


@dataclass(frozen=True)
class MapScore:
    iou: float          # tolerant IoU, 0..1
    precision: float    # tp / |M|: share of map walls that are real
    recall: float       # share of SEEN true surfaces the map has
    coverage: float     # share of all true surfaces that were seen
    mean_dist: float    # mean distance of map-occupied cells to the nearest true surface [m]
    n_map: int          # |M|
    n_ref: int          # |R_seen|


def compare(grid, ref_outline, res, tol=0.15, region=None):
    """
    Score occupancy ``grid`` (-1/0/100) against reference outline cells (same grid).

    ``region``: optional bool mask; only cells inside it are counted (distances still see
    the whole map, so a wall just outside the region still matches).
    """
    m = grid == OCC
    known = grid != UNKNOWN
    d_ref = _dist_to(ref_outline, res)
    d_map = _dist_to(m, res)
    d_known = _dist_to(known, res)
    if region is None:
        region = np.ones(grid.shape, bool)
    m_r = m & region
    ref_r = ref_outline & region
    seen = ref_r & (d_known <= tol)
    tp = int(np.count_nonzero(m_r & (d_ref <= tol)))
    fp = int(np.count_nonzero(m_r)) - tp
    fn = int(np.count_nonzero(seen & (d_map > tol)))
    n_map, n_seen, n_ref = int(np.count_nonzero(m_r)), int(np.count_nonzero(seen)), \
        int(np.count_nonzero(ref_r))
    nan = float('nan')
    return MapScore(
        iou=tp / (tp + fp + fn) if tp + fp + fn else nan,
        precision=tp / n_map if n_map else nan,
        recall=(n_seen - fn) / n_seen if n_seen else nan,
        coverage=n_seen / n_ref if n_ref else nan,
        mean_dist=float(np.mean(np.minimum(d_ref[m_r], 99.0))) if n_map else nan,
        n_map=n_map, n_ref=n_seen)


def plan_grid(layout, resolution=0.05, margin=1.0):
    """
    Return the map a perfect SLAM would build from the world plan: (grid, GridInfo).

    Obstacle outlines occupied, obstacle interiors unknown (a LiDAR never sees inside a
    building, so a SLAM map looks the same), the rest of the walled area free and ``margin`` m
    of unknown around the boundary.  Used as a reference map ("plan map") for localization.
    """
    b = layout['boundary']
    w, h = b['x_max'] - b['x_min'] + 2 * margin, b['y_max'] - b['y_min'] + 2 * margin
    info = GridInfo(resolution, (b['x_min'] - margin, b['y_min'] - margin),
                    (int(round(h / resolution)), int(round(w / resolution))))
    X, Y = info.cell_centres()
    grid = np.full(info.shape, UNKNOWN, np.int8)
    inside = (X >= b['x_min']) & (X <= b['x_max']) & (Y >= b['y_min']) & (Y <= b['y_max'])
    grid[inside] = FREE
    filled = reference_occupancy(layout, info)
    grid[filled] = UNKNOWN
    grid[outline(filled)] = OCC
    return grid, info


def save_map(grid, info, prefix):
    """Write ``grid`` as a map_server map: <prefix>.pgm (trinary) + <prefix>.yaml."""
    img = np.full(grid.shape, 205, np.uint8)        # unknown
    img[grid == FREE] = 254
    img[grid == OCC] = 0
    img = np.flipud(img)                             # grid row 0 = bottom -> image row 0 = top
    with open(prefix + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    meta = {'image': os.path.basename(prefix) + '.pgm', 'mode': 'trinary',
            'resolution': info.resolution, 'origin': [info.origin[0], info.origin[1], 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
    # free_thresh as map_saver writes it: unknown (205) has p = 50/255 = 0.196, which must
    # NOT be below free_thresh, or map_server would read every unknown cell as free
    with open(prefix + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
