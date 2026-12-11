#!/usr/bin/env python3
"""
H6 (Görev 2): can m-explore align two maps when the robots' start poses are unknown.

    python3 unknown_pose_test.py <estimate_pair binary> <full map .pgm> [saved map folders ...]

1. Synthetic: two overlapping pieces of one full map (overlap 33-89 %, B rotated 0/30/90 deg).
2. Real: pairs of saved SLAM maps (heavy vs agile of one run, heavy vs heavy and agile vs agile
   of two runs). B loses 200 columns / 100 rows (10 m / 5 m) so the true offset is never zero:
   m-explore returns the identity when it finds no match, which must not count as a success.

Ground truth comes from the map origins + spawn poses (robot maps are saved in <ns>/map).
Image convention of m-explore (checked on the synthetic pairs): B placed d columns right and
r rows down of A gives tx = -d, ty = -r pixels. Success: position error < 1 m and |yaw| < 3 deg.
"""
import itertools
import os
import re
import subprocess
import sys
import tempfile

import cv2
import yaml

SPAWN = {'heavy': (-12.5, -8.0), 'agile': (-8.0, -8.0)}
CROP_COLS, CROP_ROWS = 200, 100


def estimate(binary, a, b):
    """Return (tx, ty, yaw_deg) of map b from m-explore, in pixels."""
    out = subprocess.run([binary, a, b, '0.6'], capture_output=True, text=True).stdout
    tx, ty, yaw = map(float, re.findall(r'map1 valid=\d tx=(\S+) ty=(\S+) yaw_deg=(\S+)', out)[0])
    return tx, ty, 0.0 if yaw != yaw else yaw          # nan yaw = identity rotation


def synthetic(binary, full, tmp):
    img = cv2.imread(full, cv2.IMREAD_GRAYSCALE)
    _, w_full = img.shape
    print('synthetic pair       overlap  rot[deg]  tx err[px]  yaw est[deg]')
    for frac in (0.8, 0.6, 0.4, 0.2):
        w = int(w_full * (1 + frac) / 2)
        a, b0 = img[:, :w], img[:, w_full - w:]
        for rot in (0, 30, 90):
            b = b0
            if rot:
                c = (b0.shape[1] / 2, b0.shape[0] / 2)
                R = cv2.getRotationMatrix2D(c, rot, 1.0)
                cs, sn = abs(R[0, 0]), abs(R[0, 1])
                nw = int(b0.shape[0] * sn + b0.shape[1] * cs)
                nh = int(b0.shape[0] * cs + b0.shape[1] * sn)
                R[0, 2] += nw / 2 - c[0]
                R[1, 2] += nh / 2 - c[1]
                b = cv2.warpAffine(b0, R, (nw, nh), flags=cv2.INTER_NEAREST, borderValue=205)
            pa, pb = f'{tmp}/a.pgm', f'{tmp}/b.pgm'
            cv2.imwrite(pa, a)
            cv2.imwrite(pb, b)
            tx, _, yaw = estimate(binary, pa, pb)
            terr = f'{abs(tx + (w_full - w)):10.1f}' if rot == 0 else '         -'
            print(f'ov{frac:.0%}_rot{rot:<3d}        {(2 * w - w_full) / w:5.2f}  {rot:8d}  '
                  f'{terr}  {yaw:12.2f}')


def corner(folder, ns):
    """Map image path, world x of its left edge, world y of its top edge, resolution."""
    m = yaml.safe_load(open(f'{folder}/{ns}.yaml'))
    path = os.path.join(folder, m['image'])
    h = cv2.imread(path, cv2.IMREAD_GRAYSCALE).shape[0]
    x0, y0 = m['origin'][0] + SPAWN[ns][0], m['origin'][1] + SPAWN[ns][1]
    return path, x0, y0 + h * m['resolution'], m['resolution']


def real_pair(binary, a, b, tmp):
    pa, la, ta, r = a
    pb, lb, tb, _ = b
    cut = f'{tmp}/cut.pgm'
    cv2.imwrite(cut, cv2.imread(pb, cv2.IMREAD_GRAYSCALE)[CROP_ROWS:, CROP_COLS:])
    lb, tb = lb + CROP_COLS * r, tb - CROP_ROWS * r
    exp_tx, exp_ty = -(lb - la) / r, (tb - ta) / r
    tx, ty, yaw = estimate(binary, pa, cut)
    err = ((tx - exp_tx) ** 2 + (ty - exp_ty) ** 2) ** 0.5 * r
    return err, yaw, err < 1.0 and abs(yaw) < 3


def real(binary, folders, tmp):
    label = lambda f, ns: f'{os.path.basename(f.rstrip("/").removesuffix("/maps"))}/{ns}'  # noqa
    groups = [
        ('heavy vs agile, same run', [((f, 'heavy'), (f, 'agile')) for f in folders]),
        ('heavy vs heavy, two runs',
         [((f, 'heavy'), (g, 'heavy')) for f, g in itertools.combinations(folders, 2)][:7]),
        ('agile vs agile, two runs',
         [((f, 'agile'), (g, 'agile')) for f, g in itertools.combinations(folders, 2)][:7]),
    ]
    for name, pairs in groups:
        print(f'-- {name}')
        ok_count = 0
        for (fa, na), (fb, nb) in pairs:
            err, yaw, ok = real_pair(binary, corner(fa, na), corner(fb, nb), tmp)
            ok_count += ok
            print(f'{label(fa, na):30s} {label(fb, nb):30s} err={err:6.2f} m '
                  f'yaw={yaw:6.2f} deg  {"ok" if ok else "FAIL"}')
        print(f'   {ok_count}/{len(pairs)} aligned')


def main():
    binary, full, folders = sys.argv[1], sys.argv[2], sys.argv[3:]
    with tempfile.TemporaryDirectory() as tmp:
        synthetic(binary, full, tmp)
        if folders:
            real(binary, folders, tmp)


if __name__ == '__main__':
    main()
