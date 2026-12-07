#!/usr/bin/env python3
"""Aggregate closed-loop experiment results into tables and figures for the paper.

    python3 scripts/analyze_results.py ~/pathsense_experiments/runs [--out <dir>]

Reads every <floor>/<world>/<condition>/legs.csv and map_scores.json under the run
directory and writes to <out> (default <runs>/analysis):
  summary.md            condition table (all floors and worlds) + per-world breakdown
  table_conditions.tex  IEEE-ready LaTeX table
  legs_all.csv          every leg, concatenated
  fig_*.png             success rate, time per leg, clearance, first vs second run
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

ORDER = ['slam_direct', 'slam_graph', 'prior_graph', 'hybrid_graph', 'hybrid_graph_run2', 'oracle']
LABEL = {'slam_direct': 'SLAM only, no graph', 'slam_graph': 'SLAM + hand graph',
         'prior_graph': 'Plan prior + graph', 'hybrid_graph': 'Plan + SLAM fusion (run 1)',
         'hybrid_graph_run2': 'Plan + SLAM fusion (run 2)', 'oracle': 'Perfect map (oracle)'}


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def load(runs):
    legs, maps = [], []
    for f in sorted(glob.glob(os.path.join(runs, '**', 'legs.csv'), recursive=True)):
        with open(f) as fh:
            legs.extend(csv.DictReader(fh))
    for f in sorted(glob.glob(os.path.join(runs, '**', 'map_scores.json'), recursive=True)):
        maps.append(json.load(open(f)))
    return legs, maps


def ms(vals, d=1):
    v = np.array([x for x in vals if not math.isnan(x)])
    if len(v) == 0:
        return '–'
    if len(v) == 1:
        return f'{v[0]:.{d}f}'
    return f'{v.mean():.{d}f} ± {v.std(ddof=1):.{d}f}'


def wilson(k, n, z=1.96):
    if n == 0:
        return math.nan, math.nan
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


def cond_rows(legs, maps):
    by = defaultdict(list)
    for r in legs:
        by[r['condition']].append(r)
    mby = defaultdict(list)
    for m in maps:
        mby[m['condition']].append(m)
    out = []
    for c in [c for c in ORDER if c in by] + sorted(set(by) - set(ORDER)):
        rs = by[c]
        ok = [r for r in rs if r['success'] == '1']
        lo, hi = wilson(len(ok), len(rs))
        out.append({
            'condition': c, 'label': LABEL.get(c, c), 'legs': len(rs),
            'success': 100 * len(ok) / len(rs), 'ci': (100 * lo, 100 * hi),
            # time and length over successful legs only (failures have no meaningful duration)
            'nav_s': ms([num(r['nav_s']) for r in ok]),
            'path_m': ms([num(r['path_length']) for r in ok]),
            'first_move_s': ms([num(r['first_move_s']) for r in rs], 1),
            'min_clear': ms([num(r['min_clearance']) for r in rs], 2),
            'time_near': ms([num(r['time_near']) for r in rs], 1),
            'contacts': sum(int(r['contact']) for r in rs),
            'recoveries': ms([num(r['recoveries']) for r in rs], 2),
            'replans': ms([num(r['replans']) for r in rs], 2),
            'map_iou': ms([m['occ_iou'] for m in mby.get(c, [])], 3),
            'map_cov': ms([m['coverage'] for m in mby.get(c, [])], 3),
            '_nav': [num(r['nav_s']) for r in ok], '_clear': [num(r['min_clearance']) for r in rs],
        })
    return out


def write_md(path, rows, legs):
    L = ['# Closed-loop navigation results', '',
         f'{len(legs)} legs. Time and path length: successful legs only. Clearance: robot centre to the '
         'nearest real obstacle (ground truth), minimum over the leg; contact = clearance < 0.25 m.', '',
         '| condition | legs | success [%] (95% CI) | time/leg [s] | path [m] | first motion [s] | min clearance [m] '
         '| time < 0.3 m [s] | contacts | recoveries | graph replans | map IoU | map coverage |',
         '|' + '---|' * 13]
    for r in rows:
        L.append(f'| {r["label"]} | {r["legs"]} | {r["success"]:.1f} ({r["ci"][0]:.0f}–{r["ci"][1]:.0f}) | '
                 f'{r["nav_s"]} | {r["path_m"]} | {r["first_move_s"]} | {r["min_clear"]} | {r["time_near"]} | '
                 f'{r["contacts"]} | {r["recoveries"]} | {r["replans"]} | {r["map_iou"]} | {r["map_cov"]} |')
    by_world = defaultdict(list)
    for r in legs:
        kind = r['world'].rsplit('_s', 1)[0]
        by_world[kind].append(r)
    L += ['', '## Success rate by world type', '', '| condition | ' + ' | '.join(sorted(by_world)) + ' |',
          '|---|' + '---|' * len(by_world)]
    conds = [c for c in ORDER if any(r['condition'] == c for r in legs)]
    for c in conds:
        cells = []
        for w in sorted(by_world):
            rs = [r for r in by_world[w] if r['condition'] == c]
            cells.append(f'{100 * np.mean([r["success"] == "1" for r in rs]):.0f} % ({len(rs)})' if rs else '–')
        L.append(f'| {LABEL.get(c, c)} | ' + ' | '.join(cells) + ' |')
    open(path, 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


def write_tex(path, rows):
    L = [r'\begin{table}[t]', r'\centering', r'\caption{Closed-loop navigation in the campus simulation '
         r'(all floors and worlds). Mean $\pm$ s.d.; time over successful legs.}', r'\label{tab:closed_loop}',
         r'\setlength{\tabcolsep}{3pt}', r'\begin{tabular}{lcccccc}', r'\hline',
         r'Condition & Succ. [\%] & Time [s] & Path [m] & Min. clear. [m] & Contacts & Map IoU \\', r'\hline']
    for r in rows:
        L.append(f'{r["label"]} & {r["success"]:.0f} & {r["nav_s"]} & {r["path_m"]} & {r["min_clear"]} & '
                 f'{r["contacts"]} & {r["map_iou"]} \\\\'.replace('±', r'$\pm$'))
    L += [r'\hline', r'\end{tabular}', r'\end{table}']
    open(path, 'w').write('\n'.join(L) + '\n')


def figures(out, rows, legs):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    labels = [r['label'] for r in rows]
    fig, ax = plt.subplots(figsize=(6.5, 3.2))
    y = [r['success'] for r in rows]
    err = np.array([[r['success'] - r['ci'][0], r['ci'][1] - r['success']] for r in rows]).T
    ax.bar(range(len(rows)), y, yerr=err, capsize=3, color='#4c78a8')
    ax.set_xticks(range(len(rows)), labels, rotation=25, ha='right', fontsize=8)
    ax.set_ylabel('legs succeeded [%]')
    ax.set_ylim(0, 105)
    ax.grid(axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'fig_success.png'), dpi=200)
    plt.close(fig)
    for key, name, ylabel in (('_nav', 'fig_time.png', 'time per successful leg [s]'),
                              ('_clear', 'fig_clearance.png', 'minimum clearance per leg [m]')):
        data = [[v for v in r[key] if not math.isnan(v)] for r in rows]
        if not any(data):
            continue
        fig, ax = plt.subplots(figsize=(6.5, 3.2))
        ax.boxplot([d if d else [math.nan] for d in data], showfliers=False)
        ax.set_xticks(range(1, len(rows) + 1), labels, rotation=25, ha='right', fontsize=8)
        ax.set_ylabel(ylabel)
        ax.grid(axis='y', alpha=0.3)
        fig.tight_layout()
        fig.savefig(os.path.join(out, name), dpi=200)
        plt.close(fig)
    # first vs second run on the same legs (paired)
    r1 = {(r['floor'], r['world'], r['leg']): num(r['nav_s']) for r in legs
          if r['condition'] == 'hybrid_graph' and r['success'] == '1'}
    r2 = {(r['floor'], r['world'], r['leg']): num(r['nav_s']) for r in legs
          if r['condition'] == 'hybrid_graph_run2' and r['success'] == '1'}
    common = sorted(set(r1) & set(r2))
    if common:
        a, b = np.array([r1[k] for k in common]), np.array([r2[k] for k in common])
        fig, ax = plt.subplots(figsize=(3.6, 3.4))
        ax.scatter(a, b, s=12)
        m = max(a.max(), b.max()) * 1.05
        ax.plot([0, m], [0, m], 'k--', lw=0.8)
        ax.set_xlabel('run 1 time per leg [s]')
        ax.set_ylabel('run 2 time per leg [s]')
        ax.set_title(f'{len(common)} paired legs, median change {np.median(b - a):+.1f} s', fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'fig_run1_vs_run2.png'), dpi=200)
        plt.close(fig)
        try:
            from scipy.stats import wilcoxon
            p = wilcoxon(a, b).pvalue if len(common) >= 6 else math.nan
        except Exception:
            p = math.nan
        with open(os.path.join(out, 'summary.md'), 'a') as f:
            f.write(f'\n## Run 1 vs run 2 (paired legs)\n\n{len(common)} legs: run 1 {a.mean():.1f} s, run 2 '
                    f'{b.mean():.1f} s per leg (mean); median change {np.median(b - a):+.1f} s; '
                    f'Wilcoxon signed-rank p = {p:.3g}\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs')
    ap.add_argument('--out')
    a = ap.parse_args()
    runs = os.path.expanduser(a.runs)
    out = a.out or os.path.join(runs, 'analysis')
    os.makedirs(out, exist_ok=True)
    legs, maps = load(runs)
    if not legs:
        sys.exit(f'no legs.csv found under {runs}')
    with open(os.path.join(out, 'legs_all.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(legs[0].keys()))
        w.writeheader()
        w.writerows(legs)
    rows = cond_rows(legs, maps)
    write_md(os.path.join(out, 'summary.md'), rows, legs)
    write_tex(os.path.join(out, 'table_conditions.tex'), rows)
    figures(out, rows, legs)
    print(f'\n-> {out}')


if __name__ == '__main__':
    main()
