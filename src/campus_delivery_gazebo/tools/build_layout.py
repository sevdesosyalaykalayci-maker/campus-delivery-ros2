#!/usr/bin/env python3
"""
Build config/campus_layout.yaml for the real-scale South Campus (Görev 1, H2).

    python3 tools/build_layout.py [--preview out.png]
    python3 scripts/generate_world.py

Sources: OpenStreetMap (buildings, roads, stairs, walls), the orienteering map (ground
classes, trees) and data/campus_design.yaml (hand-made: switchback redesign, depot,
locations, robots, narrow passages).  Also writes data/ground/classes.png (input of the
ground texture) and checks that every location can be reached by the robots.
"""
import argparse
import math
import os
import re
import sys
import unicodedata

from campus_geo import (DATA_DIR, load_frame, load_frame_config, load_osm, min_area_rect,
                        osm_features, PKG_DIR, polygon_area)
import cv2
import ground_classes as gc
import numpy as np
from orienteering_map import load_georef, load_map
import street_furniture as sf
import yaml

DESIGN_FILE = os.path.join(DATA_DIR, 'campus_design.yaml')
LAYOUT_FILE = os.path.join(PKG_DIR, 'config', 'campus_layout.yaml')
CLASSES_FILE = os.path.join(DATA_DIR, 'ground', 'classes.png')
ASPHALT = 7                                   # extra ground class (drivable)
NONDRIVABLE = (gc.VEGETATION, gc.FOREST, gc.OUT_OF_BOUNDS)
# Görev 3's configs (read only): Nav2 footprints of the robots (body + 3 cm) for the
# reachability check; pedestrian routes and closable zones, kept free of street furniture
NAV_CONFIG = os.path.join(PKG_DIR, '..', 'campus_delivery_navigation', 'config')
ROBOTS_FILE = os.path.join(NAV_CONFIG, 'robots.yaml')
PEDESTRIANS_FILE = os.path.join(NAV_CONFIG, 'pedestrians.yaml')
CLOSURES_FILE = os.path.join(NAV_CONFIG, 'closures.yaml')


def robot_half_widths(path=ROBOTS_FILE):
    """Inscribed half width [m] of each robot's footprint: it fits where obstacles are farther."""
    with open(path) as f:
        robots = yaml.safe_load(f)
    out = {}
    for name, v in robots.items():
        poly = v['footprint']
        poly = yaml.safe_load(poly) if isinstance(poly, str) else poly
        out[name] = min(max(abs(p[1]) for p in poly), max(abs(p[0]) for p in poly))
    return out


TR = str.maketrans('çğıöşüÇĞİÖŞÜâÂîÎ', 'cgiosuCGIOSUaAiI')


class Grid:
    """North-up raster over the window; pixel (c, r) centre = (x0 + c*res, y1 - r*res)."""

    def __init__(self, win, res):
        self.win, self.res = win, res
        self.x0, self.y1 = win['x_min'], win['y_max']
        self.w = int(math.ceil((win['x_max'] - win['x_min']) / res))
        self.h = int(math.ceil((win['y_max'] - win['y_min']) / res))

    def zeros(self):
        return np.zeros((self.h, self.w), np.uint8)

    def px(self, x, y):
        return ((x - self.x0) / self.res, (self.y1 - y) / self.res)

    def xy(self, c, r):
        return (self.x0 + c * self.res, self.y1 - r * self.res)

    def _pts(self, pts):
        return np.round(np.array([self.px(x, y) for x, y in pts]) * 16.0).astype(np.int32)

    def fill(self, mask, poly, value=1):
        cv2.fillPoly(mask, [self._pts(poly)], value, lineType=cv2.LINE_8, shift=4)

    def line(self, mask, pts, width_m, value=1):
        cv2.polylines(mask, [self._pts(pts)], False, value,
                      thickness=max(1, int(round(width_m / self.res))), shift=4)

    def disc(self, mask, x, y, radius_m, value=1):
        c, r = self.px(x, y)
        cv2.circle(mask, (int(round(c)), int(round(r))), max(1, int(round(radius_m / self.res))),
                   value, -1)

    def at(self, mask, x, y):
        c, r = self.px(x, y)
        c, r = int(round(c)), int(round(r))
        return 0 <= r < self.h and 0 <= c < self.w and bool(mask[r, c])

    def resample(self, img, other):
        return cv2.resize(img, (other.w, other.h), interpolation=cv2.INTER_NEAREST)


def slug(name):
    m = re.search(r'\(([^)]+)\)', name)
    s = (m.group(1) if m else name).translate(TR)
    s = unicodedata.normalize('NFKD', s).encode('ascii', 'ignore').decode()
    return re.sub(r'[^a-z0-9]+', '_', s.lower()).strip('_')[:32] or 'building'


def largest_rectangle(mask):
    """Largest all-ones axis-aligned rectangle: (area, r0, c0, r1, c1), inclusive."""
    h, w = mask.shape
    heights = [0] * w
    best = (0, 0, 0, 0, 0)
    for r in range(h):
        row = mask[r]
        heights = [heights[c] + 1 if row[c] else 0 for c in range(w)]
        stack = []
        for c in range(w + 1):
            hc = heights[c] if c < w else 0
            start = c
            while stack and stack[-1][1] >= hc:
                s, hs = stack.pop()
                if hs * (c - s) > best[0]:
                    best = (hs * (c - s), r - hs + 1, s, r, c - 1)
                start = s
            stack.append((start, hc))
    return best


def building_boxes(poly, cfg, res=0.25):
    """1..max_boxes rotated boxes (cx, cy, length, width, yaw) covering a footprint."""
    cx, cy, length, width, yaw = min_area_rect(poly)
    area = abs(polygon_area(poly))
    if len(poly) <= 4 or area / (length * width) >= cfg['cover']:
        return [(cx, cy, length, width, yaw)]
    c, s = math.cos(yaw), math.sin(yaw)
    u0, v1 = -length / 2.0, width / 2.0
    cols, rows = int(math.ceil(length / res)), int(math.ceil(width / res))
    pts = [(((x - cx) * c + (y - cy) * s - u0) / res - 0.5,
            (v1 - (-(x - cx) * s + (y - cy) * c)) / res - 0.5) for x, y in poly]
    mask = np.zeros((rows, cols), np.uint8)
    cv2.fillPoly(mask, [np.round(np.array(pts) * 16).astype(np.int32)], 1, shift=4)
    total = max(1, int(mask.sum()))
    boxes = []
    while len(boxes) < cfg['max_boxes']:
        a, r0, c0, r1, c1 = largest_rectangle(mask)
        if a * res * res < 6.0:
            break
        ua, ub = u0 + c0 * res, u0 + (c1 + 1) * res
        vt, vb = v1 - r0 * res, v1 - (r1 + 1) * res
        bu, bv = (ua + ub) / 2.0, (vt + vb) / 2.0
        boxes.append((cx + bu * c - bv * s, cy + bu * s + bv * c, ub - ua, vt - vb, yaw))
        mask[r0:r1 + 1, c0:c1 + 1] = 0
        if 1.0 - mask.sum() / total >= cfg['cover']:
            break
    return boxes or [(cx, cy, length, width, yaw)]


def switchback_line(cfg):
    """Centre line of the redesigned switchback road (legs joined by half circles)."""
    ys, xe, xw, bow = cfg['legs_y'], cfg['x_east'], cfg['x_west'], cfg.get('bow', 0.0)
    pts = []
    x_from, west = cfg['x_start'], True
    for k, y in enumerate(ys):
        last = k == len(ys) - 1
        ex = cfg['exit']
        x_to = (ex['x'] - ex['radius'] * (1 if not west else -1)) if last else (xw if west else xe)
        for t in np.linspace(0.0, 1.0, 9):
            pts.append((x_from + (x_to - x_from) * t, y + bow * math.sin(math.pi * t)))
        if last:
            r = ex['radius']
            side = 1 if not west else -1
            ccx, ccy = x_to, y - r
            for t in np.linspace(0.0, math.pi / 2, 7)[1:]:
                pts.append((ccx + side * r * math.sin(t), ccy + r * math.cos(t)))
            pts.append((ex['x'], ex['y']))
            break
        r = (y - ys[k + 1]) / 2.0
        side = -1 if west else 1
        for t in np.linspace(0.0, math.pi, 13)[1:-1]:
            pts.append((x_to + side * r * math.sin(t), y - r + r * math.cos(t)))
        x_from, west = x_to, not west
    return pts


def segments_from_mask(grid, solid, eps_m, skip):
    """Simplified outline segments of a binary mask; drop those mostly inside `skip`."""
    contours, _ = cv2.findContours(solid, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    segs = []
    for cnt in contours:
        approx = cv2.approxPolyDP(cnt, eps_m / grid.res, True).reshape(-1, 2)
        if len(approx) < 2:
            continue
        for (c1, r1), (c2, r2) in zip(approx, np.roll(approx, -1, axis=0)):
            n = max(2, int(math.hypot(c2 - c1, r2 - r1)))
            cs = np.clip(np.round(np.linspace(c1, c2, n)).astype(int), 0, grid.w - 1)
            rs = np.clip(np.round(np.linspace(r1, r2, n)).astype(int), 0, grid.h - 1)
            if skip[rs, cs].mean() > 0.5:
                continue
            segs.append((grid.xy(c1, r1), grid.xy(c2, r2)))
    return segs


def clip_segment(grid, p, q, mask, step=0.2):
    """Parts of segment p-q outside `mask`, as a list of (a, b) point pairs."""
    n = max(2, int(math.dist(p, q) / step) + 1)
    ts = np.linspace(0.0, 1.0, n)
    pts = [(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t) for t in ts]
    out, start = [], None
    for i, pt in enumerate(pts):
        free = not grid.at(mask, *pt)
        if free and start is None:
            start = i
        if (not free or i == n - 1) and start is not None:
            end = i if free else i - 1
            if end > start:
                out.append((pts[start], pts[end]))
            start = None
    return out


def clip_to_window(poly, win):
    """Part of polygon ``poly`` inside the window rectangle (Sutherland-Hodgman); [] if none."""
    def at_x(x):
        return lambda a, b: (x, a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]))

    def at_y(y):
        return lambda a, b: (a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]), y)

    edges = ((lambda p: p[0] >= win['x_min'], at_x(win['x_min'])),
             (lambda p: p[0] <= win['x_max'], at_x(win['x_max'])),
             (lambda p: p[1] >= win['y_min'], at_y(win['y_min'])),
             (lambda p: p[1] <= win['y_max'], at_y(win['y_max'])))
    pts = [tuple(p) for p in poly]
    for inside, cross in edges:
        out = []
        for i, p in enumerate(pts):
            q = pts[i - 1]
            if inside(p):
                if not inside(q):
                    out.append(cross(q, p))
                out.append(p)
            elif inside(q):
                out.append(cross(q, p))
        pts = out
        if len(pts) < 3:
            return []
    return pts


def clip_line_to_window(p, q, win):
    """Part of segment p-q inside the window rectangle (Liang-Barsky); None if none."""
    t0, t1 = 0.0, 1.0
    dx, dy = q[0] - p[0], q[1] - p[1]
    for d, lo in ((-dx, p[0] - win['x_min']), (dx, win['x_max'] - p[0]),
                  (-dy, p[1] - win['y_min']), (dy, win['y_max'] - p[1])):
        if d == 0:
            if lo < 0:
                return None
            continue
        t = lo / d
        if d < 0:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return None
    return ((p[0] + t0 * dx, p[1] + t0 * dy), (p[0] + t1 * dx, p[1] + t1 * dy))


def r3(v):
    return round(float(v), 3)


def box_corners(x, y, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + u * c - w * s, y + u * s + w * c)
            for u, w in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2),
                         (sx / 2, -sy / 2))]


def place_location(spec, rects):
    """
    Location entry of the layout from its design entry.

    ``pose`` is used as given; otherwise the pose is ``gap`` m in front of the side of
    building ``near`` (its whole footprint's rectangle) that faces the point ``toward``,
    moved ``shift`` m along that side, facing the building.  ``building`` (the real
    building's name), ``narrow_only``, ``demo`` and ``bays`` are kept.
    """
    out = {}
    if 'pose' in spec:
        out['pose'] = [r3(v) for v in spec['pose']]
    else:
        cx, cy, sx, sy, yaw = rects[spec['near']]
        tx, ty = spec['toward']
        c, s = math.cos(yaw), math.sin(yaw)
        sides = [((c, s), sx / 2), ((-c, -s), sx / 2), ((-s, c), sy / 2), ((s, -c), sy / 2)]
        d = (tx - cx, ty - cy)
        (nx, ny), half = max(sides, key=lambda e: e[0][0] * d[0] + e[0][1] * d[1])
        dist = half + spec.get('gap', 2.0)
        sh = spec.get('shift', 0.0)
        out['pose'] = [r3(cx + nx * dist - ny * sh), r3(cy + ny * dist + nx * sh),
                       round(math.atan2(-ny, -nx), 4)]
    for key in ('building', 'narrow_only', 'demo', 'bays'):
        if key in spec:
            out[key] = spec[key]
    return out


def enclosure_walls(name, e):
    """Walls of a rectangular yard (centre, size [sx, sy], yaw) with a gap on one side."""
    cx, cy = e['center']
    sx, sy = e['size']
    yaw, th, h = e.get('yaw', 0.0), e.get('thickness', 0.2), e.get('height', 1.2)
    gate, side = e['gate_width'], e['gate_side']           # side: +x, -x, +y, -y (yard frame)
    c, s = math.cos(yaw), math.sin(yaw)

    def w(u, v):
        return (cx + u * c - v * s, cy + u * s + v * c)

    corners = {'+x': ((sx / 2, -sy / 2), (sx / 2, sy / 2)),
               '-x': ((-sx / 2, sy / 2), (-sx / 2, -sy / 2)),
               '+y': ((sx / 2, sy / 2), (-sx / 2, sy / 2)),
               '-y': ((-sx / 2, -sy / 2), (sx / 2, -sy / 2))}
    out = {}
    for k, (a, b) in corners.items():
        tag = k.replace('+', 'p').replace('-', 'm')
        if k != side:
            out[f'{name}_{tag}'] = [*map(r3, w(*a)), *map(r3, w(*b)), th, h]
            continue
        # the gap between the wall ends is `gate` (each wall is extended by th/2)
        length = math.dist(a, b)
        part = (length - gate - th) / 2.0
        ua = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        a2 = (a[0] + ua[0] * part, a[1] + ua[1] * part)
        b2 = (b[0] - ua[0] * part, b[1] - ua[1] * part)
        out[f'{name}_{tag}1'] = [*map(r3, w(*a)), *map(r3, w(*a2)), th, h]
        out[f'{name}_{tag}2'] = [*map(r3, w(*b2)), *map(r3, w(*b)), th, h]
    return out


def bollard_posts(name, b):
    """
    Square posts from `from` to `to` (inclusive) with clear gaps of at most `gap` m.

    Each post is written as a 2 cm long wall along the row (so its square follows the row,
    `post` + 2 cm long); with a row length of (n - 1) * (post + 0.02 + gap) the gaps are
    exactly `gap`.
    """
    (x1, y1), (x2, y2) = b['from'], b['to']
    post, h = b.get('post', 0.25), b.get('height', 1.0)
    length = math.hypot(x2 - x1, y2 - y1)
    ux, uy = (x2 - x1) / length, (y2 - y1) / length
    e = 0.01
    gaps = max(1, int(math.ceil(length / (post + 2 * e + b['gap']) - 1e-3)))
    out = {}
    for i in range(gaps + 1):
        t = i / gaps
        x, y = x1 + (x2 - x1) * t, y1 + (y2 - y1) * t
        out[f'{name}_{i}'] = [r3(x - ux * e), r3(y - uy * e), r3(x + ux * e), r3(y + uy * e),
                              post, h]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--preview', help='write a picture of the layout here')
    args = ap.parse_args()
    with open(DESIGN_FILE, encoding='utf-8') as f:
        design = yaml.safe_load(f)
    cfg_frame = load_frame_config()
    win = cfg_frame['window']
    frame = load_frame()
    feats = osm_features(load_osm(), frame)
    A, _ = load_georef()
    rgb = load_map()
    res = design['ground_resolution']
    g = Grid(win, res)

    # ---- ground classes from the map ------------------------------------------------
    img, _ = gc.warp_to_window(rgb, A, win, res)
    cls = gc.classify(img)[:g.h, :g.w]
    cls[cls == gc.BUILDING] = gc.PAVED          # OSM buildings are the obstacles
    # striped undergrowth symbols -> solid undergrowth where it is at least ~1/3 green
    nd0 = np.isin(cls, (gc.VEGETATION, gc.FOREST))
    veg = cv2.blur((cls == gc.VEGETATION).astype(np.float32), (9, 9))
    cls[nd0 & (veg > 0.33)] = gc.VEGETATION
    cls[nd0 & (veg <= 0.33)] = gc.FOREST
    cls = gc.remove_small(cls, NONDRIVABLE, design['hedge']['min_area'], res)
    cls = gc.remove_small(cls, gc.DRIVABLE, design['min_drivable_area'], res)

    # ---- OSM roads and paths stay open; switchback redesigned ----------------------
    sb = design['switchback']
    region = g.zeros()
    g.fill(region, sb['region'])
    corridor, asphalt = g.zeros(), g.zeros()
    road_lines = []
    for h in feats['highways']:
        width = design['road_widths'].get(h['kind'])
        if width is None or h['id'] in design.get('exclude_highways', []):
            continue
        keep = [p for p in h['line'] if not g.at(region, *p)]
        if len(keep) < 2:
            continue
        g.line(corridor, h['line'], width)
        if h['kind'] in design['asphalt']:
            g.line(asphalt, h['line'], width)
        road_lines.append((h['line'], width, h['kind']))
    corridor[region == 1] = 0
    asphalt[region == 1] = 0
    sb_line = switchback_line(sb)
    cls[(region == 1) & ~np.isin(cls, NONDRIVABLE)] = gc.VEGETATION      # old hairpins
    sb_mask = g.zeros()
    g.line(sb_mask, sb_line, sb['width'])
    road_lines.append((sb_line, sb['width'], 'residential'))
    nd = np.isin(cls, NONDRIVABLE)
    cls[(corridor == 1) & nd] = gc.PAVED
    cls[asphalt == 1] = ASPHALT
    cls[sb_mask == 1] = ASPHALT

    # ---- buildings ----------------------------------------------------------------
    bcfg = design['building']
    buildings, rects, bmask = {}, {}, g.zeros()
    used = set()
    for b in feats['buildings']:
        area = abs(polygon_area(b['poly']))            # whole building (for its height)
        poly = clip_to_window(b['poly'], win)          # buildings on the edge are cut there
        if (not poly or abs(polygon_area(poly)) < bcfg['min_area']
                or b['id'] in design['exclude_buildings']):
            continue
        key = design['building_keys'].get(b['id']) or (slug(b['name']) if b['name']
                                                       else f'osm_{b["id"]}')
        while key in used:
            key += '_b'
        used.add(key)
        levels = b['tags'].get('building:levels')
        try:
            levels = float(levels)
        except (TypeError, ValueError):
            levels = 4 if area > 1500 else 3 if area > 600 else 2 if area > 150 else 1
        height = round(levels * bcfg['storey'] + 1.0, 1)
        rects[key] = min_area_rect(poly)
        boxes = building_boxes(poly, bcfg)
        for i, (bx, by, sx, sy, yaw) in enumerate(boxes):
            name = key if len(boxes) == 1 else f'{key}_{i + 1}'
            buildings[name] = [r3(bx), r3(by), r3(sx), r3(sy), height, round(yaw, 4)]
        g.fill(bmask, poly)
    for name, v in design.get('extra_buildings', {}).items():
        buildings[name] = v
        x, y, sx, sy, _, yaw = v
        rects[name] = (x, y, sx, sy, yaw)
        g.fill(bmask, box_corners(x, y, sx, sy, yaw))
    # walled yards are drivable inside (their walls replace the hedges)
    for e in design.get('enclosures', {}).values():
        yard = g.zeros()
        g.fill(yard, box_corners(*e['center'], e['size'][0] + 2.0, e['size'][1] + 2.0,
                                 e.get('yaw', 0.0)))
        cls[(yard == 1) & np.isin(cls, NONDRIVABLE)] = gc.GRASS

    locations = {n: place_location(v, rects) for n, v in design.get('locations', {}).items()}

    # ---- hedges around non-drivable ground -----------------------------------------
    hc = design['hedge']
    nd = np.isin(cls, NONDRIVABLE).astype(np.uint8)
    k = int(round(hc['smooth'] / res))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    nd = cv2.morphologyEx(cv2.morphologyEx(nd, cv2.MORPH_CLOSE, ker), cv2.MORPH_OPEN, ker)
    nd[(corridor == 1) | (sb_mask == 1)] = 0
    outside = np.where(np.isin(cls, NONDRIVABLE), gc.GRASS, cls)
    smoothed = np.where(nd == 1, gc.VEGETATION, outside).astype(np.uint8)
    cls = np.where(np.isin(cls, NONDRIVABLE) & (nd == 1), cls, smoothed).astype(np.uint8)
    nd = gc.remove_small(nd, (1,), hc['min_area'], res, replace_with=0)
    cls[(nd == 0) & np.isin(cls, NONDRIVABLE)] = gc.GRASS
    bnear = cv2.dilate(bmask, np.ones((5, 5), np.uint8))
    border = g.zeros()
    border[:2, :], border[-2:, :], border[:, :2], border[:, -2:] = 1, 1, 1, 1
    solid = ((nd == 1) | (bnear == 1)).astype(np.uint8)
    hedges = segments_from_mask(g, solid, hc['simplify'], ((bnear == 1) | (border == 1)))

    walls = {}
    for b in feats['barriers']:
        if b['tags'].get('barrier') in design['barriers']['kinds']:
            for i, (p, q) in enumerate(zip(b['line'], b['line'][1:])):
                pq = clip_line_to_window(p, q, win)     # walls on the edge are cut there
                if pq and math.dist(*pq) >= 0.3:
                    bc = design['barriers']
                    walls[f'wall_{b["id"]}_{i}'] = [*map(r3, pq[0]), *map(r3, pq[1]),
                                                    bc['thickness'], bc['height']]
    # stairs: obstacles, cut back where they reach into a road (OSM joins them to its centre)
    st = design['steps']
    k = int(round((st['width'] / 2 + 0.3) / res))
    road_clear = cv2.dilate(((asphalt == 1) | (sb_mask == 1)).astype(np.uint8),
                            np.ones((2 * k + 1, 2 * k + 1), np.uint8))
    steps_mask = g.zeros()
    for h in feats['highways']:
        if h['kind'] != 'steps' or any(g.at(region, *p) for p in h['line']):
            continue
        n = 0
        for p, q in zip(h['line'], h['line'][1:]):
            pq = clip_line_to_window(p, q, win)         # stairs on the edge are cut there
            if pq is None:
                continue
            for a, b in clip_segment(g, *pq, road_clear):
                if math.dist(a, b) < 0.5:
                    continue
                walls[f'steps_{h["id"]}_{n}'] = [r3(a[0]), r3(a[1]), r3(b[0]), r3(b[1]),
                                                 st['width'], st['height']]
                g.line(steps_mask, [a, b], st['width'])
                n += 1
    for i, ((x1, y1), (x2, y2)) in enumerate(hedges):
        walls[f'hedge_{i:04d}'] = [r3(x1), r3(y1), r3(x2), r3(y2), hc['thickness'], hc['height']]
    for name, v in design.get('walls', {}).items():
        walls[name] = v
    for name, e in design.get('enclosures', {}).items():
        walls.update(enclosure_walls(name, e))
    for name, b in design.get('bollards', {}).items():
        walls.update(bollard_posts(name, b))

    # ---- trees from the map (only on drivable ground, clear of roads and buildings) --
    tc = design['trees']
    keep_out = g.zeros()
    for line, width, _ in road_lines:
        g.line(keep_out, line, width + 2 * tc['clear_of_roads'])
    kb = int(round(tc['clear_of_buildings'] / res))
    keep_out |= cv2.dilate(bmask, np.ones((2 * kb + 1, 2 * kb + 1), np.uint8))
    keep_out |= steps_mask
    stops = [p[:2] for v in design.get('robots', {}).values()
             for p in (v['spawn'], *v.get('starts', {}).values())]
    for loc in locations.values():
        stops += [loc['pose'][:2]] + [b[:2] for b in loc.get('bays', {}).values()]
    trees = []
    for x, y in gc.find_trees(rgb, A, win):
        if g.at(keep_out, x, y) or g.at(nd, x, y):
            continue
        if any(math.hypot(x - sx, y - sy) < tc['clear_of_stops'] for sx, sy in stops):
            continue
        if all(math.hypot(x - tx, y - ty) >= tc['min_spacing'] for tx, ty in trees):
            trees.append((x, y))
    trees = [[r3(x), r3(y)] for x, y in trees]

    layout = {
        'boundary': {**{k2: float(win[k2]) for k2 in ('x_min', 'x_max', 'y_min', 'y_max')},
                     'height': design['boundary_height']},
        'buildings': buildings, 'walls': walls, 'trees': trees,
        'benches': list(design.get('benches', [])),
        'locations': locations,
        'robots': design.get('robots', {}),
    }

    # ---- invented street furniture (tools/street_furniture.py) ---------------------
    n_furniture, n_map_trees = (0, 0, 0), len(trees)
    if design.get('furniture'):
        # (which roads and paths stay free is up to street_furniture's keep-out mask)
        not_road = (asphalt == 0) & (sb_mask == 0) & (bmask == 0)

        def drivable(x, y, lawn=False):
            c, r = (int(round(v)) for v in g.px(x, y))
            if not (0 <= r < g.h and 0 <= c < g.w) or not not_road[r, c]:
                return False
            return cls[r, c] == gc.GRASS if lawn else cls[r, c] in gc.DRIVABLE

        occ, f = obstacle_grid(layout, cls, g)
        fw, fb, ft = sf.place_furniture(
            layout, occ, f, road_lines, drivable, design['furniture'],
            sf.load_yaml(PEDESTRIANS_FILE, 'pedestrians'), sf.load_yaml(CLOSURES_FILE, 'zones'))
        walls.update(fw)
        layout['benches'] += fb
        layout['trees'] += ft
        n_furniture = (len(fb), len(ft), len(fw))
    write_layout(layout, design)
    os.makedirs(os.path.dirname(CLASSES_FILE), exist_ok=True)
    cv2.imwrite(CLASSES_FILE, cls)
    print(f'{len(buildings)} building boxes, {len(hedges)} hedge segments, '
          f'{sum(1 for n in walls if n.startswith("steps_"))} stair segments, '
          f'{sum(1 for n in walls if n.startswith("wall_"))} wall segments, {n_map_trees} trees')
    print(f'street furniture: {sum(1 for n in walls if n.startswith("lamp_"))} lamp posts, '
          f'{n_furniture[0]} benches, {sum(1 for n in walls if n.startswith("bin_"))} litter '
          f'bins, {n_furniture[1]} lawn trees; '
          f'{sum(1 for n in walls if n.startswith("bollard_"))} bollards')
    print('wrote', LAYOUT_FILE, 'and', CLASSES_FILE)

    reach = check_reachability(layout, cls, g)
    if args.preview:
        draw_preview(args.preview, cls, layout, g, reach, sb_line)
    return 0


def obstacle_grid(layout, cls, g, res=0.05):
    """Occupancy at `res` m: non-drivable ground, buildings, walls, trees, boundary."""
    f = Grid(g.win, res)
    occ = cv2.resize(np.isin(cls, NONDRIVABLE).astype(np.uint8), (f.w, f.h),
                     interpolation=cv2.INTER_NEAREST)
    for x, y, sx, sy, _, *rest in layout['buildings'].values():
        f.fill(occ, box_corners(x, y, sx, sy, rest[0] if rest else 0.0))
    for x1, y1, x2, y2, th, _ in layout['walls'].values():
        length = math.hypot(x2 - x1, y2 - y1)
        ux, uy = ((x2 - x1) / length, (y2 - y1) / length) if length > 1e-6 else (1.0, 0.0)
        e = th / 2.0
        f.line(occ, [(x1 - ux * e, y1 - uy * e), (x2 + ux * e, y2 + uy * e)], th)
    for x, y in layout['trees']:
        f.disc(occ, x, y, 0.25)
    for x, y, yaw in layout['benches']:
        f.fill(occ, box_corners(x, y, 1.6, 0.5, yaw))
    occ[:2, :], occ[-2:, :], occ[:, :2], occ[:, -2:] = 1, 1, 1, 1
    return occ, f


def reachable_areas(layout, cls, g):
    """
    Flood fill from each robot's spawn over the occupancy inflated by its half width.

    Returns ({robot: bool mask or None if the spawn is not free}, fine Grid).
    """
    occ, f = obstacle_grid(layout, cls, g)
    reach = {}
    for robot, half in robot_half_widths().items():
        spawn = layout['robots'].get(robot, {}).get('spawn')
        if not spawn:
            continue
        k = int(round(half / f.res))
        free = (cv2.dilate(occ, cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                                          (2 * k + 1, 2 * k + 1))) == 0)
        free = free.astype(np.uint8)
        c, r = (int(round(v)) for v in f.px(*spawn[:2]))
        reach[robot] = None
        if free[r, c]:
            mask = np.zeros((f.h + 2, f.w + 2), np.uint8)
            cv2.floodFill(free, mask, (c, r), 2)
            reach[robot] = free == 2
    return reach, f


def reachability_report(layout, reach, f):
    """[(robot, place, reachable, as_intended)] for every location and loading bay."""
    rows = []
    for robot, area in reach.items():
        for name, loc in layout['locations'].items():
            want = not (robot == 'heavy' and loc.get('narrow_only'))
            ok = area is not None and f.at(area, *loc['pose'][:2])
            rows.append((robot, name, ok, ok == want))
            bay = loc.get('bays', {}).get(robot)
            if bay:
                ok = area is not None and f.at(area, *bay[:2])
                rows.append((robot, f'{name} bay', ok, ok))
    return rows


def check_reachability(layout, cls, g):
    reach, f = reachable_areas(layout, cls, g)
    for robot, area in reach.items():
        if area is None:
            print(f'!! {robot} spawn {layout["robots"][robot]["spawn"]} is not free')
    for robot, name, ok, as_intended in reachability_report(layout, reach, f):
        print(f'  {"ok" if as_intended else "!!"} {robot:5s} -> {name:24s} '
              f'{"reachable" if ok else "not reachable"}')
    return {k: v for k, v in reach.items() if v is not None}, f


PREVIEW = {**gc.PREVIEW_COLOURS, ASPHALT: (95, 95, 100), gc.PAVED: (222, 205, 180)}


def draw_preview(path, cls, layout, g, reach, sb_line):
    out = np.zeros(cls.shape + (3,), np.uint8)
    for k, c in PREVIEW.items():
        out[cls == k] = c
    (reach_map, f) = reach
    if 'heavy' in reach_map:
        tint = cv2.resize(reach_map['heavy'].astype(np.uint8), (g.w, g.h),
                          interpolation=cv2.INTER_NEAREST) == 1
        out[tint] = (0.7 * out[tint] + 0.3 * np.array([80, 160, 255])).astype(np.uint8)
    img = out[..., ::-1].copy()

    def p(x, y):
        c, r = g.px(x, y)
        return (int(round(c)), int(round(r)))

    for x, y, sx, sy, _, *rest in layout['buildings'].values():
        pts = np.array([p(*q) for q in box_corners(x, y, sx, sy, rest[0] if rest else 0.0)],
                       np.int32)
        cv2.fillPoly(img, [pts], (70, 70, 70))
        cv2.polylines(img, [pts], True, (20, 20, 20), 1)
    for name, (x1, y1, x2, y2, th, _) in layout['walls'].items():
        col = ((0, 90, 0) if name.startswith('hedge') else (160, 40, 160)
               if name.startswith('steps') else (0, 0, 0))
        cv2.line(img, p(x1, y1), p(x2, y2), col, max(1, int(round(th / g.res))))
    for x, y in layout['trees']:
        cv2.circle(img, p(x, y), 3, (0, 150, 0), -1)
    for name, loc in layout['locations'].items():
        x, y = loc['pose'][:2]
        cv2.circle(img, p(x, y), 7, (0, 0, 255), -1)
        cv2.putText(img, name, (p(x, y)[0] + 8, p(x, y)[1] - 6), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (0, 0, 160), 1, cv2.LINE_AA)
    for robot, v in layout['robots'].items():
        x, y = v['spawn'][:2]
        cv2.circle(img, p(x, y), 6, (255, 0, 0), -1)
    for gx in range(int(math.ceil(g.win['x_min'] / 50.0)) * 50, int(g.win['x_max']) + 1, 50):
        cv2.line(img, p(gx, g.win['y_min']), p(gx, g.win['y_max']), (200, 120, 0), 1)
        cv2.putText(img, f'x={gx}', (p(gx, 0)[0] + 3, g.h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (200, 120, 0), 1, cv2.LINE_AA)
    for gy in range(int(math.ceil(g.win['y_min'] / 50.0)) * 50, int(g.win['y_max']) + 1, 50):
        cv2.line(img, p(g.win['x_min'], gy), p(g.win['x_max'], gy), (200, 120, 0), 1)
        cv2.putText(img, f'y={gy}', (3, p(0, gy)[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (200, 120, 0), 1, cv2.LINE_AA)
    cv2.imwrite(path, img)
    print('wrote', path)


def write_layout(layout, design):
    def row(v):
        return '[' + ', '.join(str(x) for x in v) + ']'

    lines = [
        '# Real-scale South Campus layout (Görev 1).  GENERATED by tools/build_layout.py from',
        '# OpenStreetMap, the orienteering map and data/campus_design.yaml - edit those, not',
        '# this file (docs/KAMPUS_PLANI.md).  The Gazebo world is generated from this file:',
        '#   python3 scripts/generate_world.py',
        '# Units: metres, yaw in radians.  x = east, y = north; origin = South Square centre.',
        '',
        'boundary: {' + ', '.join(f'{k}: {v}' for k, v in layout['boundary'].items()) + '}',
        '',
        '# name: [cx, cy, size_x, size_y, height, yaw]   (size_x along yaw)',
        'buildings:',
    ]
    lines += [f'  {k}: {row(v)}' for k, v in layout['buildings'].items()]
    lines += ['', '# name: [x1, y1, x2, y2, thickness, height]  (each wall is extended by '
              'thickness/2 at both ends)',
              '# hedge_*: edge of non-drivable ground; steps_*: stairs; wall_*: OSM walls;',
              '# lamp_*, bin_*: street furniture; bollard_*: posts of a narrow passage',
              'walls:']
    lines += [f'  {k}: {row(v)}' for k, v in layout['walls'].items()]
    lines += ['', '# [x, y]  (trunk r=0.25 m, crown visual only; map trees, then lawn trees)',
              'trees:' if layout['trees'] else 'trees: []']
    lines += [f'  - {row(v)}' for v in layout['trees']]
    lines += ['', '# [x, y, yaw]  (1.6 x 0.5 m footprint, solid base up to the seat; the seat',
              '# faces local +y)',
              'benches:' if layout['benches'] else 'benches: []']
    lines += [f'  - {row(v)}' for v in layout['benches']]
    body = yaml.safe_dump({'locations': layout['locations'], 'robots': layout['robots']},
                          sort_keys=False, allow_unicode=True, default_flow_style=None)
    lines += ['', '# Named places used by delivery requests. pose = [x, y, yaw]',
              '# narrow_only: true -> reachable only through passages narrower than heavy',
              '# bays: {robot: [x, y, yaw]} -> that robot stops here instead of at pose',
              '# demo: true -> place of the 3 tours demo, no random deliveries there',
              '# robots: spawn = default start pose; starts: {name: pose} -> launch start:=name',
              body]
    with open(LAYOUT_FILE, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines))


if __name__ == '__main__':
    sys.exit(main())
