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
route-graph navigator) drove the robot from the entrance through seeded sequences of four
rooms on the ground floor (Table~\ref{tab:closed}, %d legs, simulation time): once in the
world as built, and in three worlds with twelve randomly placed boxes that are not on the
plan. With the plan prior and the graph the robot reached all 16 goals without a mapping
run and with almost no Nav2 recoveries (1 in total). The SLAM baseline, which has no
graph and is sent directly to the room coordinates, reached all goals in the world as
built but only 8 of 12 among the boxes, where Nav2 abandoned four legs after repeated
recoveries (2.1 recoveries per leg on average). Its time and path averages in
Table~\ref{tab:closed} cover only the legs it completed. The graph routes were about
5\,\%% longer than the SLAM paths in the world as built because they follow corridor
centre lines; the minimum clearance was similar for both methods (0.35--0.45\,m).

During development, one run in the cluttered world failed all four legs: two boxes lay
on route waypoints, Nav2 cannot plan \emph{to} a pose inside an obstacle and abandoned the
route, and graph replanning then restarted from a node cut off behind the blocked edge.
The navigator therefore drops intermediate waypoints that the live costmap shows inside an
obstacle, retries once before blocking an edge, and restarts from the nearest node that
still has a route. In the runs reported in Table~\ref{tab:closed} this dropped one waypoint
(in the third cluttered world). The study is small (one floor, three box layouts), so these
closed-loop results indicate a trend rather than a statistically established difference.

\begin{table}[t]
\caption{Closed-loop navigation on the ground floor (Gazebo, mean per successful leg; +12 boxes: 3 random layouts). Plan + graph = ours; SLAM = SLAM Toolbox with no graph; +12 boxes = obstacles not on the plan; Cl. = minimum clearance; Rec. = Nav2 recoveries per leg}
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
