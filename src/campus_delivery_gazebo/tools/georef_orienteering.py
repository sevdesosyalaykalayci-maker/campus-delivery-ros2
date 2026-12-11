#!/usr/bin/env python3
"""
Fit the orienteering map to the OpenStreetMap buildings (affine: scale, rotation, shear, shift).

    python3 tools/georef_orienteering.py [map.pdf|map.png] [--check overlay.png]

No hand-picked control points: the grey building areas of the map are matched against the
OSM building polygons inside the simulated window.

1. coarse search over map scale (1:3000..1:6000) and rotation (+-12 deg), translation by
   template matching, at 2 m per pixel;
2. OpenCV ECC (affine) on blurred masks at 1 m and 0.5 m per pixel;
3. accuracy: IoU of the two building masks in the window, and the distance between the OSM
   centroid and the map centroid of every building found once in both.

Writes data/orienteering/georef.yaml (pixels of the 300 dpi render -> campus metres).
"""
import argparse
import datetime
import math
import sys

from campus_geo import load_frame, load_frame_config, load_osm, osm_features, polygon_centroid
import cv2
import numpy as np
from orienteering_map import (building_mask, GEOREF_FILE, load_map, MAP_PDF, raster_grid,
                              RENDER_DPI)
import yaml

MARGIN = 30.0          # m around the window
M_PER_PX_AT_1 = 0.0254 / RENDER_DPI   # metres on paper per pixel


def rasterise(polys, L, size, values=None):
    img = np.zeros((size[1], size[0]), np.int32 if values else np.uint8)
    for i, poly in enumerate(polys):
        pts = np.array([(L @ [x, y, 1.0])[:2] for x, y in poly]) * 16.0
        cv2.fillPoly(img, [np.round(pts).astype(np.int32)], int(values[i]) if values else 1,
                     shift=4)
    return img


def pyramid(mask, factors):
    out = {1: mask.astype(np.float32)}
    for k in factors:
        if k > 1:
            out[k] = cv2.resize(out[1], None, fx=1.0 / k, fy=1.0 / k,
                                interpolation=cv2.INTER_AREA)
    return out


def warp(levels, k, A, L, size):
    """Map mask (pyramid level k) into the raster L for px->campus matrix A."""
    S = np.diag([float(k), float(k), 1.0])
    M = L @ A @ S
    return cv2.warpAffine(levels[k], M[:2], size, flags=cv2.INTER_LINEAR), M


def blur(img, sigma):
    return cv2.GaussianBlur(img.astype(np.float32), (0, 0), sigma)


def coarse_search(levels, osm_polys, win):
    res, k = 2.0, 4
    L, size = raster_grid(win['x_min'] - MARGIN, win['x_max'] + MARGIN,
                          win['y_min'] - MARGIN, win['y_max'] + MARGIN, res)
    tmpl = blur(rasterise(osm_polys, L, size), 1.0)
    h, w = levels[k].shape
    best = None
    for denom in range(3000, 6001, 100):
        s = denom * M_PER_PX_AT_1                       # metres per full-res pixel
        for rot in np.arange(-12.0, 12.01, 1.0):
            c, sn = math.cos(math.radians(rot)), math.sin(math.radians(rot))
            lin = s * np.array([[c, -sn], [sn, c]]) @ np.diag([1.0, -1.0])
            corners = np.array([lin @ [u * k, v * k] for u, v in
                                ((0, 0), (w, 0), (0, h), (w, h))])
            xmin, ymax = corners[:, 0].min(), corners[:, 1].max()
            A = np.eye(3)
            A[:2, :2] = lin
            Lc, csize = raster_grid(xmin, corners[:, 0].max(), corners[:, 1].min(), ymax, res)
            canvas, _ = warp(levels, k, A, Lc, csize)
            if canvas.shape[0] < tmpl.shape[0] or canvas.shape[1] < tmpl.shape[1]:
                continue
            score = cv2.matchTemplate(blur(canvas, 1.0), tmpl, cv2.TM_CCOEFF_NORMED)
            _, val, _, (cx, cy) = cv2.minMaxLoc(score)
            if best is None or val > best[0]:
                # template top-left (x0, y1) sits at canvas pixel (cx, cy)
                x_c, y_c = xmin + cx * res, ymax - cy * res
                A[0, 2] = (win['x_min'] - MARGIN) - x_c
                A[1, 2] = (win['y_max'] + MARGIN) - y_c
                best = (val, denom, rot, A.copy())
    return best


def ecc_refine(levels, osm_polys, win, A, res, k, sigma):
    L, size = raster_grid(win['x_min'] - MARGIN, win['x_max'] + MARGIN,
                          win['y_min'] - MARGIN, win['y_max'] + MARGIN, res)
    tmpl = blur(rasterise(osm_polys, L, size), sigma)
    moving, _ = warp(levels, k, A, L, size)
    W = np.eye(2, 3, dtype=np.float32)
    crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 300, 1e-7)
    cc, W = cv2.findTransformECC(tmpl, blur(moving, sigma), W, cv2.MOTION_AFFINE, crit, None, 5)
    W3 = np.vstack([W.astype(float), [0, 0, 1]])
    return np.linalg.inv(L) @ np.linalg.inv(W3) @ L @ A, cc


def decompose(A):
    B = A[:2, :2] @ np.diag([1.0, -1.0])       # undo the image's downward v axis
    sx, sy = np.linalg.norm(B[:, 0]), np.linalg.norm(B[:, 1])
    rot = math.degrees(math.atan2(B[1, 0] - B[0, 1], B[0, 0] + B[1, 1]))
    shear = math.degrees(math.asin(np.dot(B[:, 0], B[:, 1]) / (sx * sy)))
    up = A[:2, :2] @ [0.0, -1.0]                 # the map's "up" in campus metres
    north = math.degrees(math.atan2(up[0], up[1]))
    return sx, sy, rot, shear, north


def evaluate(levels, buildings, win, A, res=0.5):
    L, size = raster_grid(win['x_min'], win['x_max'], win['y_min'], win['y_max'], res)
    moving, _ = warp(levels, 1, A, L, size)
    mapped = (moving > 0.5).astype(np.uint8)
    ids = rasterise([b['poly'] for b in buildings], L, size,
                    values=list(range(1, len(buildings) + 1)))
    osm_bin = (ids > 0)
    iou = float((osm_bin & (mapped > 0)).sum() / max(1, (osm_bin | (mapped > 0)).sum()))
    n, comp = cv2.connectedComponents(mapped, connectivity=8)
    # overlap table OSM building i x map component j
    both = (ids > 0) & (comp > 0)
    pairs, counts = np.unique(ids[both].astype(np.int64) * 100000 + comp[both], return_counts=True)
    best_j, best_i = {}, {}
    for p, c in zip(pairs, counts):
        i, j = int(p // 100000), int(p % 100000)
        if c > best_j.get(i, (0, 0))[1]:
            best_j[i] = (j, c)
        if c > best_i.get(j, (0, 0))[1]:
            best_i[j] = (i, c)
    Linv = np.linalg.inv(L)
    errors, missing = [], []
    for i, b in enumerate(buildings, start=1):
        area_px = int((ids == i).sum())
        if area_px == 0:
            continue
        j, c = best_j.get(i, (0, 0))
        if c < 0.3 * area_px:
            missing.append(b)
            continue
        if best_i.get(j, (0, 0))[0] != i:
            continue                                   # map blob shared by several buildings
        rows, cols = np.nonzero(comp == j)
        mx, my, _ = Linv @ [cols.mean() + 0.5, rows.mean() + 0.5, 1.0]
        ox, oy = polygon_centroid(b['poly'])
        errors.append((math.hypot(mx - ox, my - oy), b, (mx - ox, my - oy)))
    return iou, errors, missing


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('map', nargs='?', default=MAP_PDF, help='orienteering map, PDF or 300 dpi PNG')
    ap.add_argument('--check', help='write an overlay image (map + OSM outlines) here')
    args = ap.parse_args()

    cfg = load_frame_config()
    win = cfg['window']
    frame = load_frame()
    feats = osm_features(load_osm(), frame)
    inside = [b for b in feats['buildings']
              if any(win['x_min'] <= x <= win['x_max'] and win['y_min'] <= y <= win['y_max']
                     for x, y in b['poly'])]
    polys = [b['poly'] for b in inside]
    print(f'{len(inside)} OSM buildings in the window')

    rgb = load_map(args.map)
    levels = pyramid(building_mask(rgb), (2, 4))
    print(f'map {rgb.shape[1]}x{rgb.shape[0]} px, building pixels {int(levels[1].sum())}')

    score, denom, rot, A = coarse_search(levels, polys, win)
    print(f'coarse: 1:{denom}, rotation {rot:+.0f} deg, match {score:.3f}')
    for res, k, sigma in ((1.0, 2, 1.5), (0.5, 1, 1.5), (0.5, 1, 0.8)):
        A, cc = ecc_refine(levels, polys, win, A, res, k, sigma)
        print(f'ECC at {res} m/px: correlation {cc:.3f}')

    sx, sy, rot, shear, north = decompose(A)
    iou, errors, missing = evaluate(levels, inside, win, A)
    errs = sorted(e for e, _, _ in errors)
    med = float(np.median(errs))
    p90 = float(np.percentile(errs, 90))
    print(f'scale 1:{sx / M_PER_PX_AT_1:.0f} x 1:{sy / M_PER_PX_AT_1:.0f}, '
          f'rotation {rot:+.2f} deg, shear {shear:+.2f} deg, '
          f'map up = {north:+.2f} deg from true north')
    print(f'IoU {iou:.3f}; {len(errs)} buildings matched one-to-one: centroid error '
          f'median {med:.2f} m, p90 {p90:.2f} m, max {errs[-1]:.2f} m')
    for e, b, (dx, dy) in sorted(errors, key=lambda t: -t[0])[:8]:
        print(f'   {e:5.2f} m  ({dx:+.1f}, {dy:+.1f})  {b["name"] or "osm way " + str(b["id"])}')
    print(f'{len(missing)} OSM buildings with < 30 % map overlap:',
          ', '.join(b['name'] or str(b['id']) for b in missing[:20]))

    meta = {
        'source': {'file': 'bogazici_guney_oryantiring.pdf', 'render_dpi': RENDER_DPI,
                   'render': 'gs -sDEVICE=png16m -r300 (see tools/orienteering_map.py)'},
        'pixel_to_campus': [[round(float(v), 9) for v in row] for row in A[:2]],
        'map_scale': f'1:{(sx + sy) / 2 / M_PER_PX_AT_1:.0f}',
        'rotation_deg': round(rot, 3),
        'shear_deg': round(shear, 3),
        'map_up_from_true_north_deg': round(north, 3),
        'fit': {'iou': round(iou, 3), 'buildings_matched': len(errs),
                'centroid_error_m': {'median': round(med, 2), 'p90': round(p90, 2),
                                     'max': round(errs[-1], 2)},
                'osm_buildings_not_on_map': len(missing)},
        'made': datetime.date.today().isoformat(),
    }
    with open(GEOREF_FILE, 'w', encoding='utf-8') as f:
        f.write('# Orienteering map pixels (u right, v down, 300 dpi render) -> campus metres:\n'
                '#   x = a*u + b*v + c,  y = d*u + e*v + f   with [[a, b, c], [d, e, f]] below.\n'
                '# Made by tools/georef_orienteering.py; see docs/KAMPUS_PLANI.md.\n')
        yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
    print('wrote', GEOREF_FILE)

    if args.check:
        res = 0.5
        L, size = raster_grid(win['x_min'] - MARGIN, win['x_max'] + MARGIN,
                              win['y_min'] - MARGIN, win['y_max'] + MARGIN, res)
        M = (L @ A)[:2]
        img = cv2.warpAffine(np.ascontiguousarray(rgb[..., ::-1]), M, size,
                             flags=cv2.INTER_AREA, borderValue=(255, 255, 255))
        for poly in polys:
            pts = np.array([(L @ [x, y, 1.0])[:2] for x, y in poly]) * 16.0
            cv2.polylines(img, [np.round(pts).astype(np.int32)], True, (0, 0, 255), 1,
                          cv2.LINE_AA, shift=4)
        cv2.imwrite(args.check, img)
        print('wrote', args.check)
    return 0


if __name__ == '__main__':
    sys.exit(main())
