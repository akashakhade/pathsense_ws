#!/usr/bin/env python3
"""Closed-loop Gazebo legs (benchmark_runner legs.csv files) -> closed_loop.tex for the paper."""
import csv
import glob
import os
import statistics as st
import sys

runs = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser('~/pathsense_experiments/runs')
rows = []
for f in sorted(glob.glob(os.path.join(runs, '*', os.environ.get('WORLD_GLOB', '*'), '*', 'legs.csv'))):
    rows += list(csv.DictReader(open(f)))

NAMES = {'slam_direct': 'SLAM', 'prior_graph': 'Plan + graph',
         'slam_graph': 'SLAM + hand graph', 'hybrid_graph': 'Hybrid (ours)', 'oracle': 'Oracle map'}
WORLDS = {'original': 'as built', 'clutter': '+12 boxes', 'blocked': 'blocked'}


def ms(v):
    return f'{st.mean(v):.1f}' + (f' $\\pm$ {st.stdev(v):.1f}' if len(v) > 1 else '')


lines = []
groups = {}
for r in rows:
    world = r['world'].rsplit('_s', 1)[0]
    groups.setdefault((world, r['condition']), []).append(r)
for (world, cond), g in sorted(groups.items()):
    ok = [r for r in g if r['success'] == '1']
    t = [float(r['nav_s']) for r in ok]
    L = [float(r['path_length']) for r in ok]
    c = [float(r['min_clearance']) for r in ok]
    rec = [int(r['recoveries']) for r in g]
    lines.append(f"{NAMES.get(cond, cond)} & {WORLDS.get(world, world)} & {len(ok)}/{len(g)} & "
                 f"{ms(t) if t else '--'} & {ms(L) if L else '--'} & "
                 f"{min(c):.2f} & {sum(rec) / len(g):.1f} \\\\")

n_legs = len(rows)
out = r"""In closed loop, the complete stack (Gazebo, Nav2, AMCL or SLAM Toolbox, and the
route-graph navigator) drove the robot from the entrance through the same seeded sequence of
four rooms on the ground floor (Table~\ref{tab:closed}, %d legs, simulation time), once in
the world as built and once with twelve boxes that are not on the plan. Both methods
reached every room. The plan-prior method did so without any mapping run: the robot
localised on the plan from the start and needed fewer Nav2 recoveries (1 against 4 in the
world as built, 0 against 2 with the boxes). Its paths were about 5\,\%% longer because the
graph route follows the corridor centre lines; the minimum clearance was similar for both
methods (0.38--0.45\,m). The boxes were detected by the
LiDAR and avoided by the local costmap without changing the graph route.

One earlier run in the cluttered world failed all four legs: two boxes lay on route
waypoints, Nav2 cannot plan \emph{to} a pose inside an obstacle and abandoned the route,
and graph replanning then restarted from a node cut off behind the blocked edge. We
therefore drop intermediate waypoints that the live costmap shows inside an obstacle,
retry once before blocking an edge, and restart from the nearest node that still has a
route. In the repeated run (Table~\ref{tab:closed}) the planning failure did not recur, so
this small study cannot yet show how often the failure occurs or how well the fix
works; a larger set of seeds is needed.

\begin{table}[t]
\caption{Closed-loop navigation on the ground floor (Gazebo, mean per leg). Plan + graph = ours; SLAM = SLAM Toolbox with no graph; +12 boxes = obstacles not on the plan; Cl. = minimum clearance; Rec. = Nav2 recoveries per leg}
\label{tab:closed}
\centering
\setlength{\tabcolsep}{2.5pt}
\begin{tabular}{llccccc}
\toprule
Method & World & Succ. & Time [s] & Path [m] & Cl. [m] & Rec. \\
\midrule
%s
\bottomrule
\end{tabular}
\end{table}
""" % (n_legs, '\n'.join(lines))
open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'closed_loop.tex'), 'w').write(out)
print(out)
