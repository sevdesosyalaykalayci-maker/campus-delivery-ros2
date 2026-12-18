#!/usr/bin/env python3
"""
Ground classes of the campus from the orienteering map colours (ISSprOM symbols).

    python3 tools/ground_classes.py [--preview out.png]

The map is warped into the campus window (north up, RES m per pixel); every pixel gets
the class of the nearest reference colour.  Line symbols (black edges, brown contours,
purple notes, blue) carry no ground information: their pixels take the class of the
nearest non-line pixel.  Tree rings are found separately (find_trees).
"""
import argparse
import sys

from campus_geo import load_frame_config
import cv2
import numpy as np
from orienteering_map import load_georef, load_map, raster_grid

RES = 0.25

PAVED, GRASS, VEGETATION, FOREST, OUT_OF_BOUNDS, BUILDING, LINE = range(7)
NAMES = {PAVED: 'kaldırım (bej)', GRASS: 'açık alan / çim (sarı)', VEGETATION: 'bitki (yeşil)',
         FOREST: 'orman / boş (beyaz)', OUT_OF_BOUNDS: 'girilmez (zeytin)', BUILDING: 'bina',
         LINE: 'çizgi'}
DRIVABLE = (PAVED, GRASS)

# reference colours measured on the rendered map (tools/README in docs/KAMPUS_PLANI.md §3)
REFERENCE = [
    ((244, 196, 172), PAVED), ((236, 196, 172), PAVED), ((236, 196, 180), PAVED),
    ((228, 196, 180), PAVED), ((244, 196, 164), PAVED), ((236, 204, 180), PAVED),
    ((252, 188, 52), GRASS), ((252, 188, 60), GRASS), ((252, 204, 108), GRASS),
    ((52, 252, 4), VEGETATION), ((76, 236, 36), VEGETATION), ((68, 244, 20), VEGETATION),
    ((60, 252, 4), VEGETATION), ((68, 236, 28), VEGETATION),
    ((244, 252, 236), VEGETATION), ((228, 252, 220), VEGETATION), ((236, 252, 228), VEGETATION),
    ((220, 252, 204), VEGETATION), ((212, 252, 196), VEGETATION),
    ((252, 252, 252), FOREST), ((252, 252, 244), FOREST),
    ((156, 188, 4), OUT_OF_BOUNDS),
    ((124, 124, 124), BUILDING), ((132, 132, 132), BUILDING),
    ((4, 4, 4), LINE), ((188, 68, 4), LINE), ((212, 92, 4), LINE), ((204, 204, 204), LINE),
    ((160, 60, 220), LINE), ((120, 220, 250), LINE), ((60, 160, 230), LINE),
]


def warp_to_window(rgb, A, win, res=RES, interp=cv2.INTER_NEAREST):
    L, size = raster_grid(win['x_min'], win['x_max'], win['y_min'], win['y_max'], res)
    img = cv2.warpAffine(np.ascontiguousarray(rgb), (L @ A)[:2], size, flags=interp,
                         borderValue=(255, 255, 255))
    return img, L


def classify(img):
    """Class index per pixel; line pixels filled from the nearest other pixel."""
    ref = np.array([c for c, _ in REFERENCE], np.float32)
    cls_of = np.array([k for _, k in REFERENCE], np.uint8)
    flat = img.reshape(-1, 3).astype(np.float32)
    best = np.zeros(len(flat), np.int32)
    best_d = np.full(len(flat), np.inf, np.float32)
    for i, c in enumerate(ref):
        d = ((flat - c) ** 2).sum(axis=1)
        better = d < best_d
        best[better], best_d[better] = i, d[better]
    cls = cls_of[best].reshape(img.shape[:2])
    cls = refill(cls, cls == LINE)
    # anti-aliased contour lines over green look olive: keep only solid olive areas
    oob = (cls == OUT_OF_BOUNDS).astype(np.uint8)
    solid = cv2.morphologyEx(oob, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    return refill(cls, (oob == 1) & (solid == 0))


def refill(cls, mask):
    """Give the pixels of `mask` the class of the nearest pixel outside it."""
    hole = mask.astype(np.uint8)
    if not hole.any():
        return cls
    _, labels = cv2.distanceTransformWithLabels(hole, cv2.DIST_L2, 3,
                                                labelType=cv2.DIST_LABEL_PIXEL)
    seeds = np.zeros(labels.max() + 1, np.uint8)
    ys, xs = np.nonzero(hole == 0)
    seeds[labels[ys, xs]] = cls[ys, xs]
    return np.where(hole == 1, seeds[labels], cls).astype(np.uint8)


def remove_small(cls, cls_ids, min_area_m2, res=RES, replace_with=None):
    """Give components of cls_ids smaller than min_area_m2 the surrounding class."""
    mask = np.isin(cls, cls_ids).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    small = np.zeros(n, bool)
    small[1:] = stats[1:, cv2.CC_STAT_AREA] * res * res < min_area_m2
    hole = small[lab]
    if not hole.any():
        return cls
    if replace_with is not None:
        return np.where(hole, replace_with, cls).astype(np.uint8)
    return refill(cls, hole)


def find_trees(rgb, A, win):
    """
    Return campus (x, y) of the distinct-tree symbols (green rings) inside the window.

    Rings are bright-green components of 2-5 m across (the symbol size on the ground at
    1:4000, not the tree size) that are hollow.
    """
    r, g, b = (rgb[..., i].astype(np.int16) for i in range(3))
    green = ((g > 200) & (r < 120) & (b < 80)).astype(np.uint8)
    n, lab, stats, cent = cv2.connectedComponentsWithStats(green, connectivity=8)
    px_m = float(np.hypot(A[0, 0], A[1, 0]))          # metres per map pixel
    out = []
    for i in range(1, n):
        x0, y0, w, h, area = stats[i]
        dw, dh = w * px_m, h * px_m
        if not (1.8 <= dw <= 5.5 and 1.8 <= dh <= 5.5 and 0.7 <= w / h <= 1.4):
            continue
        if area / float(w * h) > 0.8:                  # a filled disc fills ~0.785
            continue
        cx, cy = cent[i]
        if green[int(round(cy)), int(round(cx))]:      # centre must be the ring's hole
            continue
        x, y, _ = A @ [cx, cy, 1.0]
        if win['x_min'] <= x <= win['x_max'] and win['y_min'] <= y <= win['y_max']:
            out.append((float(x), float(y)))
    return out


PREVIEW_COLOURS = {PAVED: (226, 200, 170), GRASS: (170, 210, 90), VEGETATION: (40, 130, 40),
                   FOREST: (110, 90, 60), OUT_OF_BOUNDS: (120, 150, 40),
                   BUILDING: (90, 90, 90), LINE: (255, 0, 255)}


def preview(cls):
    out = np.zeros(cls.shape + (3,), np.uint8)
    for k, c in PREVIEW_COLOURS.items():
        out[cls == k] = c
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--preview', help='write a colour preview of the classes here')
    args = ap.parse_args()
    win = load_frame_config()['window']
    A, _ = load_georef()
    rgb = load_map()
    img, _ = warp_to_window(rgb, A, win)
    cls = classify(img)
    total = cls.size
    for k, name in NAMES.items():
        print(f'{name:28s} {np.count_nonzero(cls == k) / total * 100:5.1f} %')
    trees = find_trees(rgb, A, win)
    print(f'{len(trees)} tree symbols in the window')
    if args.preview:
        cv2.imwrite(args.preview, preview(cls)[..., ::-1])
        print('wrote', args.preview)
    return 0


if __name__ == '__main__':
    sys.exit(main())
