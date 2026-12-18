#!/usr/bin/env python3
"""Summarise the RGB baseline runs (results/rgb_baseline/summary.csv) for the paper.

Writes, next to summary.csv:
  results_table.csv / results_table.md   mean ± std of each metric per condition
  baseline_metrics.png / .pdf            one panel per metric: mean ± std bar, runs as dots

Needs pandas and matplotlib: run it with the YOLO environment's Python,
  .venv-yolo/bin/python3 scripts/analyze_baseline.py [results/rgb_baseline]
"""

import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'results', 'rgb_baseline')
CONDITIONS = [('single', 'Single person'), ('two_person', 'Two people')]
COLORS = {'single': '#2a78d6', 'two_person': '#eb6834'}   # categorical slots 1 and 2
HATCH = {'single': '', 'two_person': '////'}               # identity without colour
INK, MUTED, GRID = '#1f1f1e', '#5f5e5a', '#d9d8d3'

# column, label, unit, decimals
METRICS = [
    ('losses_per_min', 'Target losses', 'per min', 2),
    ('reacquire_mean_s', 'Time to reacquire', 's', 2),
    ('dist_mean_m', 'Following distance', 'm', 2),
    ('wrong_switches', 'Wrong-person switches', 'per run', 2),
    ('success', 'Success rate', '%', 0),
    ('det_ms_per_frame', 'Detector time', 'ms per frame', 1),
    ('det_cpu_pct', 'Detector CPU', '% of one core', 0),
]


def main():
    df = pd.read_csv(os.path.join(OUT, 'summary.csv'))
    df['success'] = df['success'] * 100.0
    present = [(c, name) for c, name in CONDITIONS if c in set(df['condition'])]

    rows = []
    for col, label, unit, dec in METRICS + [('tracking_pct', 'Time with a target', '%', 1),
                                           ('dist_std_m', 'Following distance std', 'm', 2),
                                           ('reacquire_max_s', 'Longest reacquire', 's', 1),
                                           ('unrecovered', 'Losses never recovered', 'per run', 2),
                                           ('losses', 'Target losses', 'per run', 2),
                                           ('duration_s', 'Run length', 's', 0)]:
        row = {'metric': f'{label} ({unit})'}
        for cond, name in present:
            v = pd.to_numeric(df.loc[df['condition'] == cond, col], errors='coerce').dropna()
            if col == 'success':
                row[name] = f'{v.mean():.{dec}f}' if len(v) else '-'
            else:
                row[name] = (f'{v.mean():.{dec}f} ± {v.std(ddof=1):.{dec}f}' if len(v) > 1
                             else f'{v.mean():.{dec}f}' if len(v) else '-')
        rows.append(row)
    n_row = {'metric': 'Runs (n)'}
    for cond, name in present:
        n_row[name] = str(int((df['condition'] == cond).sum()))
    rows.insert(0, n_row)
    table = pd.DataFrame(rows)
    table.to_csv(os.path.join(OUT, 'results_table.csv'), index=False)
    with open(os.path.join(OUT, 'results_table.md'), 'w') as f:
        cols = list(table.columns)
        f.write('| ' + ' | '.join(cols) + ' |\n|' + '---|' * len(cols) + '\n')
        for _, r in table.iterrows():
            f.write('| ' + ' | '.join(str(r[c]) for c in cols) + ' |\n')
    print(table.to_string(index=False))

    plt.rcParams.update({'font.family': 'serif', 'font.serif': ['Times New Roman', 'Liberation Serif', 'DejaVu Serif'],
                         'font.size': 8, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK,
                         'xtick.color': MUTED, 'ytick.color': MUTED, 'text.color': INK,
                         'hatch.color': 'white', 'hatch.linewidth': 1.0})
    # Two-column width: every metric. One column (the paper's Fig.): following only;
    # detector cost is flat across conditions and is in the table.
    plot(df, present, METRICS, (2, 4), (7.16, 3.4), 'baseline_metrics', True)
    plot(df, present, METRICS[:5], (3, 2), (3.45, 4.3), 'baseline_metrics_column', True)


def plot(df, present, metrics, shape, figsize, fname, legend_panel):
    rng = np.random.default_rng(0)
    fig, axes = plt.subplots(*shape, figsize=figsize)
    axes = axes.ravel()
    for ax, (col, label, unit, dec) in zip(axes, metrics):
        for i, (cond, name) in enumerate(present):
            v = pd.to_numeric(df.loc[df['condition'] == cond, col], errors='coerce').dropna()
            if not len(v):
                continue
            mean = v.mean()
            std = v.std(ddof=1) if (len(v) > 1 and col != 'success') else 0
            ax.bar(i, mean, width=0.62, color=COLORS[cond], hatch=HATCH[cond],
                   edgecolor='white', linewidth=2, zorder=2)
            if std:
                ax.errorbar(i, mean, yerr=std, color=INK, capsize=3, linewidth=1, zorder=3)
            if col != 'success':
                ax.scatter(i + rng.uniform(-0.18, 0.18, len(v)), v, s=9, color=INK,
                           alpha=0.55, linewidths=0, zorder=4)
            top = max(mean + std, v.max() if col != 'success' else mean)
            ax.annotate(f'{mean:.{dec}f}', (i + 0.33, top), xytext=(0, 2),
                        textcoords='offset points', ha='left', va='bottom', fontsize=7,
                        color=INK, zorder=5)
        ax.set_title(label, fontsize=8, color=INK, pad=3)
        ax.set_ylabel(unit, fontsize=7, color=MUTED)
        ax.set_xticks(range(len(present)))
        ax.set_xticklabels([n.replace(' ', '\n') for _, n in present], fontsize=7)
        ax.set_xlim(-0.6, len(present) - 0.1)
        if col == 'success':
            ax.set_ylim(0, 105)
        else:
            ax.set_ylim(bottom=0, top=ax.get_ylim()[1] * 1.12)
        ax.grid(axis='y', color=GRID, linewidth=0.5, zorder=0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(length=0)
    if legend_panel:
        axes[-1].axis('off')
        axes[-1].text(0.02, 0.5, 'Bars: mean over runs\nWhiskers: ± 1 std\nDots: single runs\n'
                      'Hatched: two people', fontsize=7, color=MUTED, va='center',
                      transform=axes[-1].transAxes)
    fig.tight_layout(w_pad=0.8, h_pad=0.9)
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(OUT, f'{fname}.{ext}'), dpi=300)
    plt.close(fig)
    print('Wrote', os.path.join(OUT, f'{fname}.png'))


if __name__ == '__main__':
    main()
