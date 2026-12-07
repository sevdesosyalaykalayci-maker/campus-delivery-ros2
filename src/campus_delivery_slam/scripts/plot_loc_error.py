#!/usr/bin/env python3
"""
Plot localization-error CSVs written by the localization_error node.

python3 plot_loc_error.py <csv folder> [<csv folder> ...] -o out.png

One row of subplots per folder (= one experiment): position error e_xy [m] over time for
every robot, with the RMSE in the legend, and the robots' true paths on the right.
"""
import argparse
import csv
import glob
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

COLORS = {'heavy': '#1f77b4', 'agile': '#d62728'}


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    col = {k: [float(r[k]) for r in rows] for k in rows[0]} if rows else {}
    if col:
        t0 = col['t'][0]
        col['t'] = [t - t0 for t in col['t']]
    return col


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('folders', nargs='+')
    ap.add_argument('-o', '--output', default='loc_error.png')
    args = ap.parse_args()

    fig, axes = plt.subplots(len(args.folders), 2, figsize=(13, 4 * len(args.folders)),
                             gridspec_kw={'width_ratios': [2.2, 1]}, squeeze=False)
    for (ax_e, ax_p), folder in zip(axes, args.folders):
        for path in sorted(glob.glob(os.path.join(os.path.expanduser(folder), '*.csv'))):
            robot = os.path.basename(path).split('_')[2]
            d = load(path)
            if not d:
                continue
            rmse = math.sqrt(sum(e * e for e in d['e_xy']) / len(d['e_xy']))
            c = COLORS.get(robot)
            ax_e.plot(d['t'], d['e_xy'], color=c,
                      label=f'{robot}  RMSE {rmse:.2f} m, max {max(d["e_xy"]):.2f} m')
            ax_p.plot(d['x_true'], d['y_true'], color=c, label=f'{robot} (gerçek)')
            ax_p.plot(d['x_est'], d['y_est'], color=c, ls='--', lw=0.8,
                      label=f'{robot} (tahmin)')
        name = os.path.basename(os.path.normpath(folder))
        ax_e.set(title=f'{name}: konum hatası', xlabel='zaman [s]', ylabel='e_xy [m]')
        ax_e.grid(alpha=0.3)
        ax_e.legend()
        ax_p.set(title='yol (map çerçevesi)', xlabel='x [m]', ylabel='y [m]', aspect='equal')
        ax_p.grid(alpha=0.3)
        ax_p.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)
    print(f'wrote {args.output}')


if __name__ == '__main__':
    main()
