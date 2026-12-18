#!/usr/bin/env python3
"""Team test for the paper: UWB follower vs. the RGB (camera) baseline.

Reads results/rgb_baseline/summary.csv and results/uwb_team/summary.csv (both made by
scripts/rgb_baseline.sh with the same lap, start poses and conditions) and writes, in
results/uwb_team/:
  team_table.csv / team_table.md   mean ± std of each metric, per condition and follower
  team_metrics.png / .pdf          one panel per metric: RGB vs UWB in each condition

Run with the YOLO environment's Python (pandas, matplotlib):
  .venv-yolo/bin/python3 scripts/analyze_team.py
"""

import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'results')
OUT = os.path.join(ROOT, 'uwb_team')
FOLLOWERS = [('rgb', 'RGB', os.path.join(ROOT, 'rgb_baseline', 'summary.csv')),
             ('uwb', 'UWB', os.path.join(OUT, 'summary.csv'))]
CONDITIONS = [('single', 'Single person'), ('two_person', 'Two people')]
COLORS = {'rgb': '#2a78d6', 'uwb': '#1baf7a'}     # categorical slots 1 and 3
HATCH = {'rgb': '', 'uwb': '////'}
INK, MUTED, GRID = '#1f1f1e', '#5f5e5a', '#d9d8d3'

# column, label, unit, decimals
METRICS = [
    ('losses_per_min', 'Target losses', 'per min', 2),
    ('reacquire_mean_s', 'Time to reacquire', 's', 1),
    ('dist_mean_m', 'Following distance', 'm', 2),
    ('tracking_pct', 'Time with a target', '%', 0),
    ('wrong_switches', 'Wrong-person switches', 'per run', 1),
    ('success', 'Success rate', '%', 0),
]
TABLE_EXTRA = [('unrecovered', 'Unrecovered losses', 'per run', 1),
               ('det_cpu_pct', 'Perception CPU', '% of one core', 0)]


def load():
    frames = []
    for key, _, path in FOLLOWERS:
        df = pd.read_csv(path)
        df['follower'] = key
        frames.append(df)
    df = pd.concat(frames, ignore_index=True)
    df['success'] = df['success'] * 100.0
    return df


def values(df, follower, cond, col):
    return pd.to_numeric(df[(df.follower == follower) & (df.condition == cond)][col],
                         errors='coerce').dropna()


def main():
    df = load()
    rows = [{'Metric': 'Runs (n)', **{f'{fn}, {cn}': str(len(values(df, f, c, 'run')))
                                      for c, cn in CONDITIONS for f, fn, _ in FOLLOWERS}}]
    for col, label, unit, dec in METRICS + TABLE_EXTRA:
        row = {'Metric': f'{label} ({unit})'}
        for c, cn in CONDITIONS:
            for f, fn, _ in FOLLOWERS:
                v = values(df, f, c, col)
                if col == 'success':
                    row[f'{fn}, {cn}'] = f'{v.mean():.0f}' if len(v) else '-'
                else:
                    row[f'{fn}, {cn}'] = (f'{v.mean():.{dec}f} ± {v.std(ddof=1):.{dec}f}'
                                          if len(v) > 1 else '-')
        rows.append(row)
    table = pd.DataFrame(rows)
    table.to_csv(os.path.join(OUT, 'team_table.csv'), index=False)
    with open(os.path.join(OUT, 'team_table.md'), 'w') as f:
        f.write('| ' + ' | '.join(table.columns) + ' |\n|' + '---|' * len(table.columns) + '\n')
        for _, r in table.iterrows():
            f.write('| ' + ' | '.join(str(v) for v in r) + ' |\n')
    print(table.to_string(index=False))

    plt.rcParams.update({'font.family': 'serif',
                         'font.serif': ['Times New Roman', 'Liberation Serif', 'DejaVu Serif'],
                         'font.size': 8, 'axes.edgecolor': MUTED, 'text.color': INK,
                         'xtick.color': MUTED, 'ytick.color': MUTED,
                         'hatch.color': 'white', 'hatch.linewidth': 1.0})
    fig, axes = plt.subplots(3, 2, figsize=(3.45, 4.6))
    rng = np.random.default_rng(0)
    width = 0.36
    for ax, (col, label, unit, dec) in zip(axes.ravel(), METRICS):
        top = 0
        for i, (c, cn) in enumerate(CONDITIONS):
            for k, (f, fn, _) in enumerate(FOLLOWERS):
                v = values(df, f, c, col)
                if not len(v):
                    continue
                xpos = i + (k - 0.5) * width
                mean = v.mean()
                std = v.std(ddof=1) if len(v) > 1 and col != 'success' else 0
                ax.bar(xpos, mean, width=width * 0.92, color=COLORS[f], hatch=HATCH[f],
                       edgecolor='white', linewidth=1, zorder=2,
                       label=fn if i == 0 else None)
                if std:
                    ax.errorbar(xpos, mean, yerr=std, color=INK, capsize=2, linewidth=0.8,
                                zorder=3)
                if col != 'success':
                    ax.scatter(xpos + rng.uniform(-0.07, 0.07, len(v)), v, s=4, color=INK,
                               alpha=0.5, linewidths=0, zorder=4)
                top = max(top, mean + std, v.max() if col != 'success' else mean)
        ax.set_title(f'{label} ({unit})', fontsize=7.5, pad=2)
        ax.set_xticks(range(len(CONDITIONS)))
        ax.set_xticklabels([cn for _, cn in CONDITIONS], fontsize=7)
        ax.set_ylim(0, 105 if col in ('success', 'tracking_pct') else max(top * 1.1, 0.1))
        ax.grid(axis='y', color=GRID, linewidth=0.5, zorder=0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(length=0, labelsize=7)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', ncol=2, frameon=False, fontsize=7.5,
               bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout(rect=(0, 0, 1, 0.96), h_pad=0.6, w_pad=0.6)
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(OUT, f'team_metrics.{ext}'), dpi=300)
    print('Wrote', os.path.join(OUT, 'team_metrics.png'))


if __name__ == '__main__':
    main()
