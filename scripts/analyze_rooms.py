#!/usr/bin/env python3
"""Summarise the room context runs (results/room_eval/csv/*.csv) for the paper (Sec. III-A).

Per run and model: accuracy = share of 2 Hz samples whose room_context room equals the
true room (samples in a doorway count for the room the robot's centre is in); coverage
= share of samples that are not 'unknown'; accuracy when named = accuracy over the
samples that are not 'unknown'.

Writes, in results/room_eval/:
  runs.csv                       one row per run and model
  room_accuracy_table.csv / .md  mean ± std over runs, per world and model
  per_room_accuracy.csv          accuracy per room, world and model (all runs' samples)
  confusion_<world>_<model>.csv  true room x predicted room, sample counts (all runs)
  confusion_tables.md            the same, as Markdown
  room_accuracy.png / .pdf       per-room accuracy (Fig. 1), one panel per model

Run with the YOLO environment's Python (pandas, matplotlib):
  .venv-yolo/bin/python3 scripts/analyze_rooms.py [results/room_eval]
"""

import glob
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'results', 'room_eval')
WORLDS = [('world1_empty', 'World 1'), ('world2_furnished', 'World 2'),
          ('world3_kitchen', 'World 3')]
MODELS = [('household', 'Household model'), ('coco', 'COCO model')]
ROOMS = ['living', 'dining', 'bedroom', 'bathroom', 'kitchen']
ROOM_LABELS = {'living': 'Living', 'dining': 'Dining', 'bedroom': 'Bedroom',
               'bathroom': 'Bathroom', 'kitchen': 'Kitchen', 'unknown': 'Unknown',
               'overall': 'Overall'}
COLORS = {'world1_empty': '#2a78d6', 'world2_furnished': '#eb6834',
          'world3_kitchen': '#1baf7a'}               # categorical slots 1-3
HATCH = {'world1_empty': '', 'world2_furnished': '////', 'world3_kitchen': '....'}
INK, MUTED, GRID = '#1f1f1e', '#5f5e5a', '#d9d8d3'


def load():
    frames = []
    for path in sorted(glob.glob(os.path.join(OUT, 'csv', '*.csv'))):
        m = re.match(r'(.+)_run(\d+)\.csv$', os.path.basename(path))
        df = pd.read_csv(path)
        df = df[df['true_room'] != 'outside']
        df['world'], df['run'] = m.group(1), int(m.group(2))
        frames.append(df)
    return pd.concat(frames, ignore_index=True)


def fmt(v, dec=1):
    v = v.dropna()
    if len(v) > 1:
        return f'{v.mean():.{dec}f} ± {v.std(ddof=1):.{dec}f}'
    return f'{v.mean():.{dec}f}' if len(v) else '-'


def main():
    df = load()
    worlds = [(w, n) for w, n in WORLDS if w in set(df['world'])]

    runs = []
    for (world, run), g in df.groupby(['world', 'run']):
        for model, _ in MODELS:
            named = g[g[model] != 'unknown']
            runs.append({'world': world, 'run': run, 'model': model, 'samples': len(g),
                         'accuracy_pct': 100 * (g[model] == g['true_room']).mean(),
                         'coverage_pct': 100 * len(named) / len(g),
                         'accuracy_named_pct': 100 * (named[model] == named['true_room']).mean()
                         if len(named) else float('nan')})
    runs = pd.DataFrame(runs)
    runs.round(2).to_csv(os.path.join(OUT, 'runs.csv'), index=False)

    rows = []
    for world, wname in worlds:
        for model, mname in MODELS:
            r = runs[(runs.world == world) & (runs.model == model)]
            rows.append({'World': wname, 'Model': mname, 'Runs': len(r),
                         'Accuracy (%)': fmt(r['accuracy_pct']),
                         'Coverage (%)': fmt(r['coverage_pct']),
                         'Accuracy when named (%)': fmt(r['accuracy_named_pct'])})
    table = pd.DataFrame(rows)
    table.to_csv(os.path.join(OUT, 'room_accuracy_table.csv'), index=False)
    with open(os.path.join(OUT, 'room_accuracy_table.md'), 'w') as f:
        f.write('| ' + ' | '.join(table.columns) + ' |\n|' + '---|' * len(table.columns) + '\n')
        for _, r in table.iterrows():
            f.write('| ' + ' | '.join(str(v) for v in r) + ' |\n')
    print(table.to_string(index=False))

    per_room = []
    for world, _ in worlds:
        g = df[df.world == world]
        for model, _ in MODELS:
            for room in ROOMS + ['overall']:
                s = g if room == 'overall' else g[g.true_room == room]
                if len(s):
                    per_room.append({'world': world, 'model': model, 'room': room,
                                     'samples': len(s),
                                     'accuracy_pct': 100 * (s[model] == s.true_room).mean()})
    per_room = pd.DataFrame(per_room)
    per_room.round(2).to_csv(os.path.join(OUT, 'per_room_accuracy.csv'), index=False)

    with open(os.path.join(OUT, 'confusion_tables.md'), 'w') as md:
        for world, wname in worlds:
            g = df[df.world == world]
            true_rooms = [r for r in ROOMS if r in set(g.true_room)]
            for model, mname in MODELS:
                cols = true_rooms + ['unknown']
                cm = pd.crosstab(g.true_room, g[model]).reindex(
                    index=true_rooms, columns=cols, fill_value=0)
                other = set(g[model]) - set(cols)
                if other:   # a predicted room that does not exist in this world
                    for o in sorted(other):
                        cm[o] = pd.crosstab(g.true_room, g[model]).reindex(
                            index=true_rooms, fill_value=0).get(o, 0)
                cm.to_csv(os.path.join(OUT, f'confusion_{world}_{model}.csv'))
                md.write(f'\n### {wname}, {mname} (samples, all runs)\n\n')
                md.write('| True \\ Pred. | ' + ' | '.join(ROOM_LABELS.get(c, c) for c in cm.columns)
                         + ' |\n|' + '---|' * (len(cm.columns) + 1) + '\n')
                for room, r in cm.iterrows():
                    md.write(f'| {ROOM_LABELS[room]} | ' + ' | '.join(str(v) for v in r) + ' |\n')

    plt.rcParams.update({'font.family': 'serif',
                         'font.serif': ['Times New Roman', 'Liberation Serif', 'DejaVu Serif'],
                         'font.size': 8, 'axes.edgecolor': MUTED, 'text.color': INK,
                         'xtick.color': MUTED, 'ytick.color': MUTED,
                         'hatch.color': 'white', 'hatch.linewidth': 1.0})
    groups = ROOMS + ['overall']
    fig, axes = plt.subplots(len(MODELS), 1, figsize=(3.45, 3.6), sharex=True)
    width = 0.8 / len(worlds)
    for ax, (model, mname) in zip(axes, MODELS):
        for k, (world, wname) in enumerate(worlds):
            for i, room in enumerate(groups):
                s = per_room[(per_room.world == world) & (per_room.model == model)
                             & (per_room.room == room)]
                if not len(s):
                    continue
                ax.bar(i - 0.4 + width * (k + 0.5), s.accuracy_pct.iloc[0], width=width,
                       color=COLORS[world], hatch=HATCH[world], edgecolor='white',
                       linewidth=1, zorder=2, label=wname if i == 0 else None)
        ax.set_title(mname, fontsize=8, pad=3)
        ax.set_ylim(0, 100)
        ax.set_ylabel('Accuracy (%)', fontsize=7, color=MUTED)
        ax.grid(axis='y', color=GRID, linewidth=0.5, zorder=0)
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(length=0)
    axes[-1].set_xticks(range(len(groups)))
    axes[-1].set_xticklabels([ROOM_LABELS[g] for g in groups], fontsize=7)
    axes[0].legend(fontsize=7, frameon=False, ncol=len(worlds), loc='upper center',
                   bbox_to_anchor=(0.5, 1.32))
    fig.tight_layout(h_pad=0.8)
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(OUT, f'room_accuracy.{ext}'), dpi=300)
    print('Wrote', os.path.join(OUT, 'room_accuracy.png'))


if __name__ == '__main__':
    main()
