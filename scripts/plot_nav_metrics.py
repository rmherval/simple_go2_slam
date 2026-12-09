#!/usr/bin/env python3
"""Summarise and plot the CSV written by the nav_metrics node.

  python3 plot_nav_metrics.py /root/ros2_ws/nav_results/runs.csv

Writes, next to the CSV:
  summary.csv / summary.md   mean and std per controller and scenario
  metrics.png                one panel per metric (mean +- std, runs as dots)
  paths_<scenario>.png       walked paths of every run, coloured by controller
Needs only matplotlib (pip install matplotlib if missing).
"""

import csv
import glob
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

# Fixed colour per controller, so it never changes between figures.
COLORS = {'dwb': '#257de0', 'rpp': '#f47230', 'mppi': '#00b894'}
OTHER = ['#f2a600', '#ee7fac', '#008a17']
METRICS = [
    ('time_s', 'Time to goal (s)', True),
    ('path_walked_m', 'Path walked (m)', True),
    ('path_ratio', 'Walked / planned length', True),
    ('final_xy_error_m', 'Final position error (m)', True),
    ('final_yaw_error_deg', 'Final heading error (deg)', True),
    ('recoveries', 'Recoveries per run', False),
    ('amcl_xy_std_mean_m', 'AMCL position std, mean (m)', False),
]
TEXT = '#333333'
GRID = '#e5e5e5'


def num(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def mean_std(values):
    values = [v for v in values if v is not None]
    if not values:
        return None, None, 0
    m = sum(values) / len(values)
    s = math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1)) \
        if len(values) > 1 else 0.0
    return m, s, len(values)


def color_for(controller, controllers):
    if controller in COLORS:
        return COLORS[controller]
    extra = [c for c in controllers if c not in COLORS]
    return OTHER[extra.index(controller) % len(OTHER)]


def style(ax, title):
    ax.set_title(title, loc='left', fontsize=10, color=TEXT)
    ax.spines[['top', 'right']].set_visible(False)
    ax.spines[['left', 'bottom']].set_color('#999999')
    ax.tick_params(colors=TEXT, labelsize=8)
    ax.yaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    csv_path = sys.argv[1]
    out_dir = os.path.dirname(os.path.abspath(csv_path))
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit('No runs in ' + csv_path)

    controllers = sorted({r['controller'] for r in rows},
                         key=lambda c: (list(COLORS).index(c)
                                        if c in COLORS else 99, c))
    scenarios = sorted({r['scenario'] for r in rows})
    groups = defaultdict(list)
    for r in rows:
        groups[(r['controller'], r['scenario'])].append(r)

    # ---- summary table ------------------------------------------------------
    header = ['controller', 'scenario', 'runs', 'success_rate']
    for key, _, _ in METRICS:
        header += [key + '_mean', key + '_std']
    table = []
    for c in controllers:
        for s in scenarios:
            runs = groups.get((c, s))
            if not runs:
                continue
            ok = [r for r in runs if r['success'] == '1']
            line = [c, s, len(runs), round(len(ok) / len(runs), 3)]
            for key, _, only_success in METRICS:
                src = ok if only_success else runs
                m, sd, _ = mean_std([num(r[key]) for r in src])
                line += ['' if m is None else round(m, 3),
                         '' if sd is None else round(sd, 3)]
            table.append(line)
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='') as f:
        csv.writer(f).writerows([header] + table)

    md = ['| Controller | Scenario | Runs | Success | Time (s) | '
          'Walked (m) | Walked/plan | Final error (cm) | Heading error (deg) '
          '| Recoveries | AMCL std (cm) |',
          '|' + '---|' * 11]
    for line in table:
        d = dict(zip(header, line))

        def ms(key, scale=1.0, nd=2):
            m, s = d[key + '_mean'], d[key + '_std']
            if m == '':
                return '-'
            return f'{m * scale:.{nd}f} ± {s * scale:.{nd}f}'
        md.append(
            f"| {d['controller']} | {d['scenario']} | {d['runs']} | "
            f"{d['success_rate'] * 100:.0f}% | {ms('time_s', nd=1)} | "
            f"{ms('path_walked_m')} | {ms('path_ratio')} | "
            f"{ms('final_xy_error_m', 100, 1)} | "
            f"{ms('final_yaw_error_deg', nd=1)} | "
            f"{ms('recoveries', nd=1)} | "
            f"{ms('amcl_xy_std_mean_m', 100, 1)} |"
        )
    md.append('')
    md.append('Time, path, and final errors are over successful runs only; '
              'values are mean ± std.')
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    print('\n'.join(md))

    # ---- metric panels -------------------------------------------------------
    panels = [('success', 'Success rate (%)', False)] + METRICS
    cols = 4
    nrows = math.ceil(len(panels) / cols)
    fig, axes = plt.subplots(nrows, cols, figsize=(4 * cols, 3.2 * nrows))
    axes = axes.ravel()
    width = 0.8 / len(controllers)
    for ax, (key, title, only_success) in zip(axes, panels):
        for i, c in enumerate(controllers):
            xs, means, stds = [], [], []
            for j, s in enumerate(scenarios):
                runs = groups.get((c, s), [])
                if key != 'success' and only_success:
                    runs = [r for r in runs if r['success'] == '1']
                vals = [num(r[key]) for r in runs]
                if key == 'success':
                    vals = [v * 100 for v in vals if v is not None]
                m, sd, n = mean_std(vals)
                if m is None:
                    continue
                x = j - 0.4 + width * (i + 0.5)
                xs.append(x)
                means.append(m)
                stds.append(sd if key != 'success' else 0)
                if key != 'success':
                    ax.scatter([x] * n, [v for v in vals if v is not None],
                               s=10, color=TEXT, alpha=0.5, zorder=3,
                               linewidths=0)
            ax.bar(xs, means, width * 0.9, color=color_for(c, controllers),
                   label=c.upper(), zorder=2)
            if key != 'success':
                low = [min(sd, m) for m, sd in zip(means, stds)]
                ax.errorbar(xs, means, yerr=[low, stds], fmt='none', ecolor=TEXT,
                            elinewidth=1, capsize=3, zorder=4)
        ax.set_xticks(range(len(scenarios)))
        ax.set_xticklabels(scenarios)
        style(ax, title)
    for ax in axes[len(panels):]:
        ax.axis('off')
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper right', frameon=False, ncol=3)
    fig.suptitle('Controller comparison (bars: mean, whiskers: std, '
                 'dots: runs)', x=0.01, ha='left', fontsize=11, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(os.path.join(out_dir, 'metrics.png'), dpi=200)
    print('Saved', os.path.join(out_dir, 'metrics.png'))

    # ---- path overlays ---------------------------------------------------------
    paths_dir = os.path.join(out_dir, 'paths')
    for s in scenarios:
        fig, ax = plt.subplots(figsize=(6, 6))
        seen = set()
        plan_drawn = False
        for r in rows:
            if r['scenario'] != s:
                continue
            c = r['controller']
            base = os.path.join(
                paths_dir, f"run_{int(r['run_id']):03d}_{c}_{s}")
            walked = glob.glob(base + '_walked.csv')
            if walked:
                with open(walked[0]) as f:
                    pts = [(float(p['x']), float(p['y']))
                           for p in csv.DictReader(f)]
                if pts:
                    ax.plot(*zip(*pts), color=color_for(c, controllers),
                            linewidth=1.5, alpha=0.8,
                            label=None if c in seen else c.upper())
                    seen.add(c)
            plan = glob.glob(base + '_plan.csv')
            if plan and not plan_drawn:
                with open(plan[0]) as f:
                    pts = [(float(p['x']), float(p['y']))
                           for p in csv.DictReader(f)]
                ax.plot(*zip(*pts), color='#999999', linewidth=1,
                        linestyle='--', label='first plan (run '
                        f"{r['run_id']})")
                plan_drawn = True
            gx, gy = num(r['goal_x']), num(r['goal_y'])
            if gx is not None:
                ax.plot(gx, gy, marker='x', color=TEXT, markersize=8)
        ax.set_aspect('equal')
        ax.set_xlabel('x in map (m)', color=TEXT)
        ax.set_ylabel('y in map (m)', color=TEXT)
        style(ax, f'Walked paths, scenario "{s}" (x = goal)')
        ax.xaxis.grid(True, color=GRID, linewidth=0.8)
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        name = os.path.join(out_dir, f'paths_{s}.png')
        fig.savefig(name, dpi=200)
        print('Saved', name)


if __name__ == '__main__':
    main()
