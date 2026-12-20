"""
Invented street furniture of the campus world.

Lamp posts along the roads, benches (some with a litter bin) along the paths and extra
trees on the lawns.  The team decided on 2026-12-18 that the world need not match the
campus one to one, so these are not taken from a map.  tools/build_layout.py calls
place_furniture(); the settings are `furniture` in data/campus_design.yaml.  Rules, so
that the world stays as easy to drive as before:

- nothing on a road or path (plus `road_margin`), within `stop_clearance` of a delivery
  place, loading bay or spawn, within `pedestrian_clearance` of a pedestrian route
  (campus_delivery_navigation config/pedestrians.yaml), within `zone_clearance` of a
  closable zone (config/closures.yaml) or inside a `keep_clear` circle;
- only on drivable ground;
- every object either touches an obstacle (gap <= `touch`) and leaves `clear` m to every
  other obstacle, or leaves `clear` m to all of them: it never makes a gap that a robot
  could drive into and get stuck in (PROGRESS known issue 14).

The result is deterministic: candidates are taken in a fixed order, the lawn trees from a
seeded random lattice.
"""
import math

import cv2
import numpy as np
import yaml


def corners(x, y, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + u * c - w * s, y + u * s + w * c)
            for u, w in ((sx / 2, sy / 2), (-sx / 2, sy / 2), (-sx / 2, -sy / 2),
                         (sx / 2, -sy / 2))]


def along(line, spacing, start):
    """(point, unit direction) every `spacing` m along a polyline, the first at `start` m."""
    out, s, s_next = [], 0.0, start
    for p, q in zip(line, line[1:]):
        length = math.dist(p, q)
        if length < 1e-6:
            continue
        d = ((q[0] - p[0]) / length, (q[1] - p[1]) / length)
        while s_next <= s + length:
            t = s_next - s
            out.append(((p[0] + d[0] * t, p[1] + d[1] * t), d))
            s_next += spacing
        s += length
    return out


class Placer:
    """Occupancy (fine grid) that accepts an object only where it follows the rules."""

    def __init__(self, f, occ, keep, touch, clear):
        self.f, self.occ, self.keep = f, occ.copy(), keep
        kt, kc = int(round(touch / f.res)), int(round(clear / f.res))
        self.ker_t = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * kt + 1, 2 * kt + 1))
        self.ker_c = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * kc + 1, 2 * kc + 1))
        self.pad = kc + 2

    def _local(self, shape):
        """Pixel window (r0, r1, c0, c1) around a footprint and its mask in that window."""
        f = self.f
        if shape[0] == 'disc':
            _, x, y, r = shape
            ext = [(x - r, y - r), (x + r, y + r)]
        else:
            ext = corners(*shape[1:])
        px = np.array([f.px(*p) for p in ext])
        c0 = int(math.floor(px[:, 0].min())) - self.pad
        c1 = int(math.ceil(px[:, 0].max())) + self.pad + 1
        r0 = int(math.floor(px[:, 1].min())) - self.pad
        r1 = int(math.ceil(px[:, 1].max())) + self.pad + 1
        if c0 < 0 or r0 < 0 or c1 > f.w or r1 > f.h:
            return None
        m = np.zeros((r1 - r0, c1 - c0), np.uint8)
        if shape[0] == 'disc':
            c, r = f.px(x, y)
            cv2.circle(m, (int(round(c)) - c0, int(round(r)) - r0),
                       max(1, int(round(shape[3] / f.res))), 1, -1)
        else:
            pts = np.round((px - [c0, r0]) * 16.0).astype(np.int32)
            cv2.fillPoly(m, [pts], 1, lineType=cv2.LINE_8, shift=4)
        return (r0, r1, c0, c1), m

    def try_add(self, shape):
        """Add the object if it follows the rules; return whether it was added."""
        loc = self._local(shape)
        if loc is None:
            return False
        (r0, r1, c0, c1), m = loc
        occ, keep = self.occ[r0:r1, c0:c1], self.keep[r0:r1, c0:c1]
        if (occ & m).any() or (keep & m).any():
            return False
        near = cv2.dilate(m, self.ker_t).astype(bool)
        far = cv2.dilate(m, self.ker_c).astype(bool)
        # obstacles it touches are allowed; any other one must be farther than `clear`
        n, labels = cv2.connectedComponents(occ, connectivity=8)
        touched = set(np.unique(labels[near & (occ > 0)])) - {0}
        others = (labels > 0) & ~np.isin(labels, list(touched))
        if (others & far).any():
            return False
        occ |= m
        return True


def keep_out_mask(f, roads, layout, cfg, pedestrians, zones, skip_kinds=()):
    """Fine-grid mask of the places that must stay free of furniture (roads but `skip_kinds`)."""
    keep = np.zeros((f.h, f.w), np.uint8)
    for line, width, kind in roads:
        if kind not in skip_kinds:
            f.line(keep, line, width + 2.0 * cfg['road_margin'])
    stops = [p[:2] for v in layout['robots'].values()
             for p in (v['spawn'], *v.get('starts', {}).values())]
    for loc in layout['locations'].values():
        stops += [loc['pose'][:2]] + [b[:2] for b in (loc.get('bays') or {}).values()]
    for x, y in stops:
        f.disc(keep, x, y, cfg['stop_clearance'])
    for ped in pedestrians.values():
        f.line(keep, ped['waypoints'], 2.0 * cfg['pedestrian_clearance'])
    k = int(round(cfg['zone_clearance'] / f.res))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    for z in zones.values():
        zone = np.zeros_like(keep)
        f.fill(zone, z['polygon'])
        keep |= cv2.dilate(zone, ker)
    for x, y, r in cfg.get('keep_clear', []):
        f.disc(keep, x, y, r)
    return keep


def r3(v):
    return round(float(v), 3)


def place_furniture(layout, occ, f, roads, drivable, cfg, pedestrians, zones):
    """
    Lamp posts, benches, litter bins and lawn trees.

    occ: fine-grid occupancy of the layout (build_layout.obstacle_grid); roads: [(line,
    width, kind)]; drivable(x, y): ground there is drivable and not a road.  Returns
    (walls {name: [x1, y1, x2, y2, thickness, height]}, benches [[x, y, yaw]],
    trees [[x, y]]).  Posts are written as 2 cm long walls along their facing direction,
    so that their square follows the road or path.
    """
    # lamp posts may stand at the kerb, on a footway beside the road; the rest may not
    placer = Placer(f, occ, keep_out_mask(f, roads, layout, cfg, pedestrians, zones,
                                          cfg['lamps']['on_kinds']),
                    cfg['touch'], cfg['clear'])
    walls, benches, trees = {}, [], []

    def post(name, x, y, d, size, height):
        e = 0.01
        walls[name] = [r3(x - d[0] * e), r3(y - d[1] * e), r3(x + d[0] * e), r3(y + d[1] * e),
                       size, height]

    # ---- lamp posts along the roads, alternating sides, the arm over the road -------
    lc = cfg['lamps']
    lamps, side = [], 1
    for line, width, kind in roads:
        if kind not in lc['kinds']:
            continue
        for (px, py), d in along(line, lc['spacing'], lc['spacing'] / 2.0):
            n = (-d[1], d[0])
            done = False
            for off in (width / 2.0 + 0.45, width / 2.0 + 0.8, width / 2.0 + 1.2):
                for sd in (side, -side):
                    x, y = px + n[0] * sd * off, py + n[1] * sd * off
                    if (not drivable(x, y) or any(math.hypot(x - a, y - b) < lc['min_dist']
                                                  for a, b in lamps)):
                        continue
                    yaw = math.atan2(-n[1] * sd, -n[0] * sd)       # arm toward the road
                    if placer.try_add(('box', x, y, lc['post'], lc['post'], yaw)):
                        lamps.append((x, y))
                        post(f'lamp_{len(lamps) - 1:03d}', x, y,
                             (math.cos(yaw), math.sin(yaw)), lc['post'], lc['height'])
                        done = True
                        break
                if done:
                    break
            side = -side

    # ---- benches along the paths, facing them; a litter bin beside every n-th ----------
    placer.keep = keep_out_mask(f, roads, layout, cfg, pedestrians, zones)
    bc, nc = cfg['benches'], cfg['bins']
    n_bins = 0
    for line, width, kind in roads:
        if kind not in bc['kinds']:
            continue
        for (px, py), d in along(line, bc['spacing'], bc['spacing'] / 2.0):
            n = (-d[1], d[0])
            done = False
            for off in (width / 2.0 + 0.55, width / 2.0 + 0.9):
                for sd in (side, -side):
                    x, y = px + n[0] * sd * off, py + n[1] * sd * off
                    if (not drivable(x, y) or any(math.hypot(x - a, y - b) < bc['min_dist']
                                                  for a, b, _ in benches)):
                        continue
                    front = (-n[0] * sd, -n[1] * sd)                # seat faces the path
                    yaw = math.atan2(-front[0], front[1])
                    if not placer.try_add(('box', x, y, 1.6, 0.5, yaw)):
                        continue
                    benches.append([r3(x), r3(y), round(yaw, 4)])
                    done = True
                    if (len(benches) - 1) % nc['every'] == 0:
                        dist = 0.8 + nc['gap'] + nc['size'] / 2.0
                        u = (math.cos(yaw), math.sin(yaw))
                        for s2 in (1, -1):
                            bx, by = x + u[0] * s2 * dist, y + u[1] * s2 * dist
                            if drivable(bx, by) and placer.try_add(
                                    ('box', bx, by, nc['size'], nc['size'], yaw)):
                                post(f'bin_{n_bins:03d}', bx, by, u, nc['size'], nc['height'])
                                n_bins += 1
                                break
                    break
                if done:
                    break
            side = -side

    # ---- extra trees on the lawns (seeded jittered lattice) --------------------------
    tc = cfg['trees']
    rng = np.random.default_rng(cfg['seed'])
    win = f.win
    existing = [tuple(t) for t in layout['trees']]
    step = tc['spacing']
    for gy in np.arange(win['y_min'] + step / 2, win['y_max'], step):
        for gx in np.arange(win['x_min'] + step / 2, win['x_max'], step):
            jx, jy = rng.uniform(-0.4, 0.4, 2) * step
            x, y = gx + jx, gy + jy
            if len(trees) >= tc['max'] or not drivable(x, y, lawn=True):
                continue
            if any(math.hypot(x - a, y - b) < tc['min_dist'] for a, b in existing):
                continue
            if placer.try_add(('disc', x, y, 0.25)):
                trees.append([r3(x), r3(y)])
                existing.append((x, y))
    return walls, benches, trees


def load_yaml(path, key):
    with open(path, encoding='utf-8') as fh:
        return yaml.safe_load(fh)[key]
