#!/usr/bin/env python3
"""
Bake the ground texture of the Gazebo world from data/ground/classes.png.

    python3 tools/ground_texture.py          # after tools/build_layout.py

Every ground class gets a procedural surface (asphalt, paving stones, grass, bushes, forest
soil); the result is one JPEG that generate_world.py stretches over the whole campus
window.  Deterministic (fixed random seed).
"""
import os
import sys

from build_layout import ASPHALT, CLASSES_FILE
from campus_geo import PKG_DIR
import cv2
import ground_classes as gc
import numpy as np

TEXTURE_FILE = os.path.join(PKG_DIR, 'worlds', 'textures', 'south_campus_ground.jpg')
WIDTH = 4096                                  # px; ~8 cm per pixel over 330 m
QUALITY = 85


def noise(shape, cell_px, rng):
    """Smooth value noise in [-1, 1] with features of about cell_px pixels."""
    h, w = shape
    small = rng.standard_normal((max(2, h // cell_px + 2), max(2, w // cell_px + 2)))
    big = cv2.resize(small.astype(np.float32), (w + 2 * cell_px, h + 2 * cell_px),
                     interpolation=cv2.INTER_CUBIC)[cell_px:cell_px + h, cell_px:cell_px + w]
    return np.clip(big / 2.0, -1.0, 1.0)


def fbm(shape, rng, cells=(64, 16, 4), weights=(0.5, 0.3, 0.2)):
    return sum(wt * noise(shape, c, rng) for c, wt in zip(cells, weights))


def surface(kind, shape, px_m, rng):
    """RGB float32 image of one surface type."""
    h, w = shape
    n = fbm(shape, rng)
    grain = rng.standard_normal(shape).astype(np.float32)
    if kind == 'asphalt':
        base, amp = np.array([72, 74, 78], np.float32), 10.0
        img = base + (amp * n + 6.0 * grain)[..., None]
    elif kind == 'paved':
        base = np.array([196, 186, 170], np.float32)
        img = base + (10.0 * n + 5.0 * grain)[..., None]
        # 0.5 m x 0.25 m paving stones with darker joints, rows shifted by half a stone
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32) * px_m
        row = np.floor(yy / 0.25)
        joint = ((np.mod(yy, 0.25) < px_m) |
                 (np.mod(xx + 0.25 * np.mod(row, 2), 0.5) < px_m))
        img[joint] -= 28.0
    elif kind == 'grass':
        base = np.array([96, 142, 62], np.float32)
        img = base + (np.array([14, 20, 8], np.float32) * n[..., None] +
                      np.array([10, 14, 6], np.float32) * grain[..., None])
    elif kind == 'vegetation':
        blob = noise(shape, 12, rng)
        base = np.array([52, 92, 40], np.float32)
        img = base + (np.array([16, 26, 10], np.float32) * blob[..., None] +
                      np.array([8, 10, 6], np.float32) * grain[..., None])
    elif kind == 'forest':
        litter = noise(shape, 10, rng)
        soil = np.array([104, 84, 58], np.float32) + 14.0 * n[..., None]
        leaves = np.array([58, 84, 42], np.float32) + 10.0 * n[..., None]
        mix = np.clip(0.5 + litter, 0.0, 1.0)[..., None]
        img = soil * (1 - mix) + leaves * mix + 7.0 * grain[..., None]
    elif kind == 'garden':
        base = np.array([120, 146, 64], np.float32)
        img = base + (12.0 * n + 6.0 * grain)[..., None]
    else:
        raise ValueError(kind)
    return img


KINDS = {gc.PAVED: 'paved', ASPHALT: 'asphalt', gc.GRASS: 'grass',
         gc.VEGETATION: 'vegetation', gc.FOREST: 'forest', gc.OUT_OF_BOUNDS: 'garden'}


def bake(cls, width=WIDTH, seed=7):
    """Return the BGR uint8 texture for class raster `cls` (north up)."""
    h0, w0 = cls.shape
    height = int(round(width * h0 / w0))
    px_m = 0.25 * w0 / width                         # classes.png is 0.25 m per pixel
    best = np.zeros((height, width), np.float32)
    label = np.zeros((height, width), np.uint8)
    for k in np.unique(cls):
        m = cv2.resize((cls == k).astype(np.float32), (width, height),
                       interpolation=cv2.INTER_LINEAR)
        m = cv2.GaussianBlur(m, (0, 0), 2.5)
        better = m > best
        best[better], label[better] = m[better], k
    rng = np.random.default_rng(seed)
    out = np.zeros((height, width, 3), np.float32)
    for k, kind in KINDS.items():
        mask = label == k
        if not mask.any():
            continue
        ys, xs = np.nonzero(mask)
        y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
        tile = surface(kind, (y1 - y0, x1 - x0), px_m, rng)
        sub = mask[y0:y1, x0:x1]
        out[y0:y1, x0:x1][sub] = tile[sub]
    other = ~np.isin(label, list(KINDS))
    out[other] = (196, 186, 170)
    return np.clip(out, 0, 255).astype(np.uint8)[..., ::-1]


def main():
    cls = cv2.imread(CLASSES_FILE, cv2.IMREAD_UNCHANGED)
    if cls is None:
        print('run tools/build_layout.py first:', CLASSES_FILE, 'is missing')
        return 1
    img = bake(cls)
    os.makedirs(os.path.dirname(TEXTURE_FILE), exist_ok=True)
    cv2.imwrite(TEXTURE_FILE, img, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
    print(f'wrote {TEXTURE_FILE} ({img.shape[1]}x{img.shape[0]}, '
          f'{os.path.getsize(TEXTURE_FILE) / 1e6:.1f} MB)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
