"""
map_quality: score saved maps against the ground-truth world (tolerant IoU, see map_metrics).

ros2 run campus_delivery_slam map_quality ~/campus_delivery_maps/deneyA
ros2 run campus_delivery_slam map_quality ~/campus_delivery_maps/deneyA --tol 0.1 --png figs/
ros2 run campus_delivery_slam map_quality --export-plan ~/campus_delivery_maps/plan/campus
ros2 run campus_delivery_slam map_quality --export-plan maps/campus --plan-resolution 0.1

For a folder written by save_maps.sh it scores campus.yaml (merged map, frame "map") and
<ns>.yaml (robot map, frame <ns>/map: moved to "map" by the robot's spawn position).
Rows: whole map, west half (x < 0, heavy's tour) and east half (x >= 0, agile's tour).
"""
import argparse
import glob
import os

from ament_index_python.packages import get_package_share_directory
from campus_delivery_slam.map_metrics import (compare, load_map, plan_grid, reference_outline,
                                              save_map)
import numpy as np
import yaml


def score_file(path, layout, tol, png=None):
    ns = os.path.splitext(os.path.basename(path))[0]
    spawn = layout['robots'].get(ns, {}).get('spawn', (0.0, 0.0, 0.0))
    grid, info = load_map(path, offset=spawn[:2])
    ref = reference_outline(layout, info)
    X, _ = info.cell_centres()
    rows = [('all', None), ('west x<0', X < 0), ('east x>=0', X >= 0)]
    out = []
    for name, region in rows:
        s = compare(grid, ref, info.resolution, tol, region)
        out.append((ns, name, s))
    if png:
        _plot(grid, ref, info, os.path.join(png, f'{ns}_vs_reference.png'),
              f'{ns}: SLAM walls (black) over true surfaces (red)')
    return out


def _plot(grid, ref, info, png, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    img = np.full(grid.shape + (3,), 0.8)
    img[grid == 0] = 1.0
    img[ref] = (0.9, 0.1, 0.1)                     # true surfaces (red) ...
    img[grid == 100] = 0.0                          # ... under the map's walls (black)
    r, (ox, oy) = info.resolution, info.origin
    fig, ax = plt.subplots(figsize=(11, 9))
    ax.imshow(img, origin='lower', interpolation='nearest',
              extent=[ox, ox + grid.shape[1] * r, oy, oy + grid.shape[0] * r])
    ax.set(title=title, xlabel='x [m] (map)', ylabel='y [m] (map)')
    fig.tight_layout()
    fig.savefig(png, dpi=130)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('maps', nargs='*', help='map .yaml files or save_maps.sh folders')
    ap.add_argument('--export-plan', metavar='PREFIX',
                    help='write the perfect map of the world plan to PREFIX.pgm/.yaml')
    ap.add_argument('--plan-resolution', type=float, default=0.05,
                    help='cell size of --export-plan [m] (0.1 for the real-scale campus)')
    ap.add_argument('--tol', type=float, default=0.15, help='match tolerance [m]')
    ap.add_argument('--layout', default=os.path.join(
        get_package_share_directory('campus_delivery_gazebo'), 'config', 'campus_layout.yaml'))
    ap.add_argument('--png', metavar='DIR', help='write <map>_vs_reference.png overlays here')
    a = ap.parse_args()
    with open(a.layout) as f:
        layout = yaml.safe_load(f)
    if a.export_plan:
        prefix = os.path.expanduser(a.export_plan)
        os.makedirs(os.path.dirname(prefix) or '.', exist_ok=True)
        save_map(*plan_grid(layout, a.plan_resolution), prefix)
        print(f'plan map -> {prefix}.pgm/.yaml')
    files = []
    for m in a.maps:
        files += sorted(glob.glob(os.path.join(m, '*.yaml'))) if os.path.isdir(m) else [m]
    print(f'tolerance {a.tol} m   (IoU: 1 = perfect; mean_dist ~ map offset)')
    print(f'{"map":8} {"region":10} {"IoU":>6} {"prec":>6} {"recall":>6} {"cover":>6} '
          f'{"mean_d[m]":>9} {"cells":>7}')
    if a.png:
        os.makedirs(a.png, exist_ok=True)
    for f in files:
        for ns, region, s in score_file(f, layout, a.tol, a.png):
            print(f'{ns:8} {region:10} {s.iou:6.3f} {s.precision:6.3f} {s.recall:6.3f} '
                  f'{s.coverage:6.3f} {s.mean_dist:9.3f} {s.n_map:7d}')
