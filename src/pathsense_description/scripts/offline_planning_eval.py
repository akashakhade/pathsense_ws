#!/usr/bin/env python3
"""Offline (no ROS, no Gazebo) planning experiments on the three campus floors.

    python3 scripts/offline_planning_eval.py                    # -> results/offline/
    python3 scripts/offline_planning_eval.py --grid-pairs 5     # quicker

E1  Graph construction   hand-drawn vs generated (skeleton) graph: size, loops, build time
E2  Risk-aware routing   all lobby/room pairs, lambda sweep; routes scored on the GROUND
                         TRUTH map (obstacles the plan does not show included)
E3  Blocked corridor     a corridor the plan shows open is closed (make_variants 'blocked').
                         Graph-level recovery: block the edge where the robot gets stuck and
                         replan, vs. the hand graph (a tree: no alternative route exists)
E4  Planning effort      A* on the route graph vs 8-connected A* on the 5 cm prior grid
E5  Multi-floor          optimal stair choice on the building graph vs "take the stair
                         nearest to the start"

All numbers are route-level (the robot is not simulated). Closed-loop numbers come from
run_experiments.sh in Gazebo.
"""
import argparse
import csv
import itertools
import json
import math
import os
import random
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from pathsense_core.floors import load_floors  # noqa: E402
from pathsense_core.graph import RouteGraph  # noqa: E402
from pathsense_core.grid import Grid  # noqa: E402
from pathsense_core.gridplan import astar_grid, nearest_passable, passable_mask  # noqa: E402
from pathsense_core.metrics import summarize  # noqa: E402
from pathsense_core.multifloor import Building, node_id  # noqa: E402
from pathsense_core.risk import RiskField, densify  # noqa: E402
from pathsense_core.autograph import build_floor_graph, places_from_hand_graph, stairs_from_world  # noqa: E402

LAMBDAS = [0.0, 0.25, 0.5, 1.0, 2.0]
TIGHT = 0.60      # m: clearance below this counts as a tight passage


def score_polyline(pl, gt_field, step=0.05):
    pts = densify(pl, step)
    seg = np.hypot(*np.diff(pts, axis=0).T)
    cl = gt_field.clearance_at(pts[:, 0], pts[:, 1])
    rk = gt_field.risk_at(pts[:, 0], pts[:, 1])
    L = float(seg.sum())
    tight = float(seg[(cl[1:] < TIGHT)].sum())
    return {'length': L, 'mean_clearance': float(np.average(cl[1:], weights=seg)) if L else float(cl[0]),
            'tight_length': tight, 'mean_risk': float(np.average(rk[1:], weights=seg)) if L else 0.0,
            'min_clearance': float(cl.min())}


def write_csv(path, rows):
    if not rows:
        return
    keys = list(rows[0].keys())
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def fmt(s, digits=2):
    return f'{s["mean"]:.{digits}f} ± {s["std"]:.{digits}f}'


# ---------------------------------------------------------------------------------- E1
def e1_graphs(cfg, out):
    rows = []
    for fl in cfg['floors']:
        prior = Grid.load(fl['prior_map'])
        hand = RouteGraph.load(fl['hand_graph'])
        t = time.perf_counter()
        auto, info = build_floor_graph(prior, places_from_hand_graph(fl['hand_graph']), stairs_from_world(fl['world']))
        rows.append({'floor': fl['name'], 'rooms': len(hand.rooms()),
                     'hand_nodes': len(hand.nodes), 'hand_edges': len(hand.edges), 'hand_loops': hand.cyclomatic_number(),
                     'auto_nodes': len(auto.nodes), 'auto_edges': len(auto.edges), 'auto_loops': auto.cyclomatic_number(),
                     'auto_build_s': round(time.perf_counter() - t, 3), 'unattached': len(info['unattached']),
                     'map_cells': prior.shape[0] * prior.shape[1]})
    write_csv(os.path.join(out, 'e1_graphs.csv'), rows)
    return rows


# ---------------------------------------------------------------------------------- E2
def e2_risk(cfg, out, max_pairs):
    rows, per_lambda, examples = [], {}, {}
    rng = random.Random(0)
    for fl in cfg['floors']:
        prior, gt = Grid.load(fl['prior_map']), Grid.load(fl['gt_map'])
        f_prior, f_gt = RiskField(prior), RiskField(gt)
        g = RouteGraph.load(fl['auto_graph'])
        hand = RouteGraph.load(fl['hand_graph'])
        places = ['lobby'] + g.rooms()
        pairs = list(itertools.combinations(places, 2))
        if max_pairs and len(pairs) > max_pairs:
            pairs = rng.sample(pairs, max_pairs)
        base = {}
        for lam in LAMBDAS:
            g.apply_risk(f_prior, lam)
            for a, b in pairs:
                path, _ = g.route(a, b)
                if path is None:
                    continue
                s = score_polyline(g.route_polyline(path), f_gt)
                key = (a, b)
                if lam == 0.0:
                    base[key] = (path, s)
                changed = path != base[key][0]
                rows.append({'floor': fl['name'], 'graph': 'auto', 'lambda': lam, 'start': a, 'goal': b,
                             'changed': int(changed), **{k: round(v, 4) for k, v in s.items()},
                             'length_overhead_pct': round(100 * (s['length'] / base[key][1]['length'] - 1), 3)
                             if base[key][1]['length'] > 0 else 0.0,
                             'tight_reduction_m': round(base[key][1]['tight_length'] - s['tight_length'], 3)})
                if lam == 1.0 and changed:
                    gain = base[key][1]['tight_length'] - s['tight_length']
                    if gain > examples.get(fl['name'], (0,))[0]:
                        examples[fl['name']] = (gain, base[key][0], path, key)
        for a, b in pairs:     # hand-drawn graph, straight edges, for reference
            path, _ = hand.route(a, b, weight='length')
            if path is None:
                continue
            s = score_polyline(hand.route_polyline(path), f_gt)
            rows.append({'floor': fl['name'], 'graph': 'hand', 'lambda': 0.0, 'start': a, 'goal': b, 'changed': 0,
                         **{k: round(v, 4) for k, v in s.items()}, 'length_overhead_pct': 0.0,
                         'tight_reduction_m': 0.0})
        if fl['name'] in examples:
            _, p0, p1, key = examples[fl['name']]
            g.apply_risk(f_prior, 0.0)
            pl0 = g.route_polyline(p0)
            pl1 = g.route_polyline(p1)
            examples[fl['name']] = {'prior': prior, 'plain': pl0, 'risk': pl1, 'pair': key}
    write_csv(os.path.join(out, 'e2_risk_routes.csv'), rows)
    for lam in LAMBDAS:
        rs = [r for r in rows if r['graph'] == 'auto' and r['lambda'] == lam]
        per_lambda[lam] = {
            'changed_pct': 100 * np.mean([r['changed'] for r in rs]),
            'length': summarize([r['length'] for r in rs]),
            'overhead': summarize([r['length_overhead_pct'] for r in rs]),
            'tight': summarize([r['tight_length'] for r in rs]),
            'mean_clear': summarize([r['mean_clearance'] for r in rs]),
            'risk': summarize([r['mean_risk'] for r in rs]),
            'n': len(rs)}
    hand_rows = [r for r in rows if r['graph'] == 'hand']
    per_lambda['hand'] = {'length': summarize([r['length'] for r in hand_rows]),
                          'tight': summarize([r['tight_length'] for r in hand_rows]),
                          'mean_clear': summarize([r['mean_clearance'] for r in hand_rows]),
                          'risk': summarize([r['mean_risk'] for r in hand_rows]),
                          'min_clear_below_robot': 100 * np.mean([r['min_clearance'] < 0.25 for r in hand_rows]),
                          'n': len(hand_rows)}
    per_lambda['auto_min_clear_below_robot'] = 100 * np.mean(
        [r['min_clearance'] < 0.25 for r in rows if r['graph'] == 'auto' and r['lambda'] == 0.0])
    return per_lambda, examples


# ---------------------------------------------------------------------------------- E3
def blocked_edges(g, prior, gt):
    """Edges whose polyline crosses ground-truth obstacles that the plan does not show."""
    new = gt.occupied() & ~prior.occupied()
    out = set()
    for key, e in g.edges.items():
        pts = densify(e['polyline'], 0.05)
        r, c = gt.world_to_cell(pts[:, 0], pts[:, 1])
        ok = gt.inside(r, c)
        if new[r[ok], c[ok]].any():
            out.add(key)
    return out


def e3_blocked(cfg, out, var_dir, seeds):
    from make_variants import make_variant
    rows = []
    for fl in cfg['floors']:
        prior = Grid.load(fl['prior_map'])
        for seed in seeds:
            man = make_variant(fl, 'blocked', seed, 0, var_dir)
            gt = Grid.load(man['gt_map'])
            for gname, path_ in (('auto', fl['auto_graph']), ('hand', fl['hand_graph'])):
                g = RouteGraph.load(path_)
                bad = blocked_edges(g, prior, gt)
                for room in g.rooms():
                    plan, _ = g.route('lobby', room, weight='length')
                    if plan is None:
                        continue
                    hit = next((i for i, (a, b) in enumerate(zip(plan, plan[1:])) if frozenset((a, b)) in bad), None)
                    oracle_g = RouteGraph.load(path_)
                    oracle_g.blocked = set(bad)
                    _, oracle = oracle_g.route('lobby', room, weight='length')
                    if hit is None:
                        rows.append({'floor': fl['name'], 'seed': seed, 'graph': gname, 'room': room, 'affected': 0,
                                     'recovered': 1, 'executed_m': g.route_stats(plan)['length'],
                                     'oracle_m': oracle, 'detour_pct': 0.0})
                        continue
                    # robot drives to the blocking point (middle of the blocked edge), sees the
                    # barrier, drives back to the last node, blocks the edge and replans
                    e = g.edge(plan[hit], plan[hit + 1])
                    to_node = g.route_stats(plan[:hit + 1])['length']
                    wasted = e['length']          # half the edge there and half back
                    g.blocked = set()
                    g.blocked.add(frozenset((plan[hit], plan[hit + 1])))
                    re, re_len = g.route(plan[hit], room, weight='length')
                    # further blocked edges on the new route are discovered the same way
                    extra = 0.0
                    while re is not None:
                        h2 = next((i for i, (a, b) in enumerate(zip(re, re[1:])) if frozenset((a, b)) in bad), None)
                        if h2 is None:
                            break
                        extra += g.route_stats(re[:h2 + 1])['length'] + g.edge(re[h2], re[h2 + 1])['length']
                        g.blocked.add(frozenset((re[h2], re[h2 + 1])))
                        re, re_len = g.route(re[h2], room, weight='length')
                    ok = re is not None
                    total = to_node + wasted + extra + (re_len if ok else 0.0)
                    rows.append({'floor': fl['name'], 'seed': seed, 'graph': gname, 'room': room, 'affected': 1,
                                 'recovered': int(ok), 'executed_m': round(total, 3) if ok else math.nan,
                                 'oracle_m': round(oracle, 3) if math.isfinite(oracle) else math.nan,
                                 'detour_pct': round(100 * (total / oracle - 1), 2) if ok and math.isfinite(oracle) else math.nan})
                    g.blocked = set()
    write_csv(os.path.join(out, 'e3_blocked.csv'), rows)
    summ = {}
    for gname in ('auto', 'hand'):
        rs = [r for r in rows if r['graph'] == gname]
        aff = [r for r in rs if r['affected']]
        summ[gname] = {'routes': len(rs), 'affected': len(aff),
                       'recovered_pct': 100 * np.mean([r['recovered'] for r in aff]) if aff else math.nan,
                       'detour': summarize([r['detour_pct'] for r in aff if r['recovered']])}
    return summ


# ---------------------------------------------------------------------------------- E4
def e4_effort(cfg, out, n_pairs):
    rows = []
    rng = random.Random(1)
    for fl in cfg['floors']:
        prior = Grid.load(fl['prior_map'])
        mask = passable_mask(prior)
        g = RouteGraph.load(fl['auto_graph']).apply_risk(RiskField(prior), 1.0)
        rooms = g.rooms()
        for _ in range(n_pairs):
            a, b = rng.sample(['lobby'] + rooms, 2)
            t = time.perf_counter()
            path, _, exp_g = g.astar(a, b)
            tg = time.perf_counter() - t
            Lg = g.route_stats(path)['length']
            s = nearest_passable(mask, *map(int, prior.world_to_cell(*g.xy(a))))
            e = nearest_passable(mask, *map(int, prior.world_to_cell(*g.xy(b))))
            t = time.perf_counter()
            cells, Lc, exp_c = astar_grid(mask, s, e, prior.res)
            tc = time.perf_counter() - t
            rows.append({'floor': fl['name'], 'start': a, 'goal': b, 'graph_expanded': exp_g,
                         'graph_ms': round(1000 * tg, 3), 'graph_len_m': round(Lg, 2),
                         'grid_expanded': exp_c, 'grid_ms': round(1000 * tc, 1),
                         'grid_len_m': round(Lc, 2) if cells else math.nan,
                         'len_ratio': round(Lg / Lc, 3) if cells and Lc > 0 else math.nan})
    write_csv(os.path.join(out, 'e4_effort.csv'), rows)
    return {'graph_expanded': summarize([r['graph_expanded'] for r in rows]),
            'grid_expanded': summarize([r['grid_expanded'] for r in rows]),
            'graph_ms': summarize([r['graph_ms'] for r in rows]),
            'grid_ms': summarize([r['grid_ms'] for r in rows]),
            'len_ratio': summarize([r['len_ratio'] for r in rows]), 'n': len(rows)}


# ---------------------------------------------------------------------------------- E5
def e5_multifloor(cfg, out, n_pairs):
    bpath = os.path.join(cfg['root'], 'config', 'auto', 'building.yaml')
    b = Building.load(bpath)
    rng = random.Random(2)
    rooms = [(f, r) for f in b.order for r in b.floors[f].rooms()]
    rows = []
    for _ in range(n_pairs):
        (fa, ra), (fb, rb) = rng.sample(rooms, 2)
        while fa == fb:
            (fa, ra), (fb, rb) = rng.sample(rooms, 2)
        t = time.perf_counter()
        legs, cost = b.route(node_id(fa, ra), node_id(fb, rb), weight='length')
        dt = time.perf_counter() - t
        # naive: take the stairwell nearest (straight line) to the start, then shortest path
        naive = naive_route_cost(b, fa, ra, fb, rb)
        stairs = [leg['stair'] for leg in legs if 'stair' in leg]
        rows.append({'start': f'{fa}:{ra}', 'goal': f'{fb}:{rb}', 'floors_crossed': abs(b.order.index(fa) - b.order.index(fb)),
                     'optimal_m': round(cost, 2), 'naive_m': round(naive, 2) if math.isfinite(naive) else math.nan,
                     'saving_pct': round(100 * (1 - cost / naive), 2) if math.isfinite(naive) and naive > 0 else math.nan,
                     'stairs_used': ' '.join(s[0].split(':')[1] for s in stairs), 'plan_ms': round(1000 * dt, 2)})
    write_csv(os.path.join(out, 'e5_multifloor.csv'), rows)
    return {'n': len(rows), 'stair_edges': len(b.stair_edges),
            'saving': summarize([r['saving_pct'] for r in rows]),
            'better_pct': 100 * np.mean([r['saving_pct'] > 0.5 for r in rows if not math.isnan(r['saving_pct'])]),
            'unreachable_naive': sum(math.isnan(r['naive_m']) for r in rows),
            'plan_ms': summarize([r['plan_ms'] for r in rows])}


def naive_route_cost(b, fa, ra, fb, rb):
    """Greedy: at each floor take the stair (that goes the right way) nearest to where the robot is."""
    step = 1 if b.order.index(fb) > b.order.index(fa) else -1
    cur_f, cur_n, total = fa, ra, 0.0
    while cur_f != fb:
        nxt_f = b.order[b.order.index(cur_f) + step]
        g = b.floors[cur_f]
        x, y = g.xy(cur_n)
        options = [n for n, v in g.nodes.items() if v['type'] == 'stair' and n in b.floors[nxt_f].nodes]
        if not options:
            return math.inf
        s = min(options, key=lambda n: math.hypot(g.nodes[n]['x'] - x, g.nodes[n]['y'] - y))
        _, c = g.route(cur_n, s, weight='length')
        if not math.isfinite(c):
            return math.inf
        total += c + b.stair_cost_m
        cur_f, cur_n = nxt_f, s
    _, c = b.floors[fb].route(cur_n, rb, weight='length')
    return total + c


# ---------------------------------------------------------------------------------- figures + report
def figures(out, per_lambda, examples):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lams = LAMBDAS
    fig, ax = plt.subplots(figsize=(5.2, 3.4))
    ov = [per_lambda[l]['overhead']['mean'] for l in lams]
    tight = [per_lambda[l]['tight']['mean'] for l in lams]
    ax.plot(lams, ov, 'o-', color='#1f5fbf', label='route length overhead [%]')
    ax.set_xlabel('risk weight λ')
    ax.set_ylabel('length overhead [%]', color='#1f5fbf')
    ax2 = ax.twinx()
    ax2.plot(lams, tight, 's--', color='#d62728', label=f'tight length (< {TIGHT} m clearance)')
    ax2.set_ylabel(f'route length with clearance < {TIGHT} m [m]', color='#d62728')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'fig_lambda_sweep.png'), dpi=200)
    plt.close(fig)
    for name, ex in examples.items():
        if not isinstance(ex, dict):
            continue
        prior = ex['prior']
        fig, ax = plt.subplots(figsize=(7, 5))
        img = np.where(prior.occupied(), 0.0, np.where(prior.unknown(), 0.8, 1.0))
        ax.imshow(img, origin='lower', cmap='gray', extent=prior.extent, vmin=0, vmax=1)
        for pl, col, lab in ((ex['plain'], '#1f5fbf', 'shortest (λ = 0)'), (ex['risk'], '#d62728', 'risk-aware (λ = 1)')):
            p = np.asarray(pl)
            ax.plot(p[:, 0], p[:, 1], '-', color=col, lw=2.2, label=lab)
        pts = np.vstack([np.asarray(ex['plain']), np.asarray(ex['risk'])])
        ax.set_xlim(pts[:, 0].min() - 4, pts[:, 0].max() + 4)
        ax.set_ylim(pts[:, 1].min() - 4, pts[:, 1].max() + 4)
        ax.set_title(f'{name} floor: {ex["pair"][0]} → {ex["pair"][1]}')
        ax.legend(loc='best', fontsize=8)
        ax.set_aspect('equal')
        fig.tight_layout()
        fig.savefig(os.path.join(out, f'fig_route_{name}.png'), dpi=200)
        plt.close(fig)


def report(out, e1, e2, e3, e4, e5, args):
    L = ['# Offline planning results', '',
         f'Generated by `scripts/offline_planning_eval.py` (route level, no robot simulation). '
         f'Clearance and risk are measured on the ground-truth maps. Tight = clearance < {TIGHT} m.', '',
         '## E1: graph construction', '',
         '| floor | rooms | hand nodes / edges / loops | generated nodes / edges / loops | build [s] | unattached |',
         '|---|---|---|---|---|---|']
    for r in e1:
        L.append(f'| {r["floor"]} | {r["rooms"]} | {r["hand_nodes"]} / {r["hand_edges"]} / {r["hand_loops"]} | '
                 f'{r["auto_nodes"]} / {r["auto_edges"]} / {r["auto_loops"]} | {r["auto_build_s"]:.2f} | {r["unattached"]} |')
    L += ['', '## E2: risk-aware routing (generated graph, all floors)', '',
          '| λ | routes changed [%] | length [m] | length overhead [%] | tight length [m] | mean clearance [m] | mean risk |',
          '|---|---|---|---|---|---|---|']
    for lam in LAMBDAS:
        s = e2[lam]
        L.append(f'| {lam} | {s["changed_pct"]:.1f} | {fmt(s["length"], 1)} | {fmt(s["overhead"], 2)} | '
                 f'{fmt(s["tight"], 2)} | {fmt(s["mean_clear"], 2)} | {fmt(s["risk"], 2)} |')
    h = e2['hand']
    L.append(f'| hand graph | n/a | {fmt(h["length"], 1)} | n/a | {fmt(h["tight"], 2)} | {fmt(h["mean_clear"], 2)} | '
             f'{fmt(h["risk"], 2)} |')
    L += ['', f'Routes whose straight/curved line passes closer than the robot half-width (0.25 m) to a real '
              f'obstacle: hand graph {h["min_clear_below_robot"]:.1f} %, generated graph '
              f'{e2["auto_min_clear_below_robot"]:.1f} %. (Nav2 still plans on the grid between waypoints; this '
              f'measures how good the waypoints themselves are.)', '',
          f'## E3: blocked corridor (seeds {args.seeds})', '',
          '| graph | lobby→room routes | affected by the block | recovered by graph replanning [%] | detour vs. oracle [%] |',
          '|---|---|---|---|---|']
    for g in ('auto', 'hand'):
        s = e3[g]
        L.append(f'| {g} | {s["routes"]} | {s["affected"]} | {s["recovered_pct"]:.1f} | '
                 f'{fmt(s["detour"], 1) if s["detour"]["n"] else "n/a"} |')
    loops = ', '.join(f'{r["floor"]} {r["hand_loops"]} vs {r["auto_loops"]}' for r in e1)
    L += ['', f'Independent loops (hand vs generated graph): {loops}. A block on a corridor with no loop '
              'around it cuts the rooms behind it off at graph level; detours are relative to each graph\'s own '
              'oracle route (block known in advance). Wasted distance = drive to the barrier in the middle of the '
              'edge and back. At execution level Nav2 may still find a grid detour between two waypoints.', '',
          f'## E4: planning effort ({e4["n"]} random pairs)', '',
          '| planner | expanded nodes | time [ms] |', '|---|---|---|',
          f'| A* on generated graph | {fmt(e4["graph_expanded"], 0)} | {fmt(e4["graph_ms"], 3)} |',
          f'| 8-connected A* on 5 cm grid | {fmt(e4["grid_expanded"], 0)} | {fmt(e4["grid_ms"], 0)} |', '',
          f'Graph route length / grid shortest path length: {fmt(e4["len_ratio"], 3)} '
          f'(graph routes follow corridor centre lines, grid routes hug inflated walls).', '',
          f'## E5: multi-floor routing ({e5["n"]} random cross-floor room pairs, {e5["stair_edges"]} stair edges)', '',
          f'- optimal stair choice is shorter than "nearest stair from the start" in {e5["better_pct"]:.1f} % of '
          f'missions; mean saving {fmt(e5["saving"], 1)} %',
          f'- planning time on the building graph: {fmt(e5["plan_ms"], 2)} ms', '']
    open(os.path.join(out, 'summary.md'), 'w').write('\n'.join(L))
    print('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=None, help='default: <package>/results/offline')
    ap.add_argument('--max-pairs', type=int, default=0, help='limit E2 pairs per floor (0 = all)')
    ap.add_argument('--grid-pairs', type=int, default=15, help='E4 pairs per floor')
    ap.add_argument('--mf-pairs', type=int, default=300, help='E5 missions')
    ap.add_argument('--seeds', type=int, nargs='*', default=[1, 2, 3], help='E3 blocked-world seeds')
    a = ap.parse_args()
    cfg = load_floors()
    out = a.out or os.path.join(cfg['root'], 'results', 'offline')
    os.makedirs(out, exist_ok=True)
    var_dir = os.path.join(out, 'worlds')
    t0 = time.time()
    print('E1 ...', flush=True)
    e1 = e1_graphs(cfg, out)
    print('E2 ...', flush=True)
    e2, examples = e2_risk(cfg, out, a.max_pairs)
    print('E3 ...', flush=True)
    e3 = e3_blocked(cfg, out, var_dir, a.seeds)
    print('E4 ...', flush=True)
    e4 = e4_effort(cfg, out, a.grid_pairs)
    print('E5 ...', flush=True)
    e5 = e5_multifloor(cfg, out, a.mf_pairs)
    figures(out, e2, examples)
    json.dump({'e1': e1, 'e2': {str(k): v for k, v in e2.items()}, 'e3': e3, 'e4': e4, 'e5': e5},
              open(os.path.join(out, 'summary.json'), 'w'), indent=1, default=float)
    report(out, e1, e2, e3, e4, e5, a)
    print(f'\nDone in {time.time() - t0:.0f} s -> {out}')


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    main()
