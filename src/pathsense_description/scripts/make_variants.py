#!/usr/bin/env python3
"""Create "plan mismatch" worlds: the real building differs from its floor plan.

    python3 scripts/make_variants.py --floor ground --kind clutter --n 12 --seed 1
    python3 scripts/make_variants.py --floor first  --kind blocked --seed 3
    python3 scripts/make_variants.py --all --seeds 1 2 3 --out ~/pathsense_experiments/worlds

kinds
  clutter : n boxes (benches, carts, bins: 0.4-0.9 m) dropped along corridors and rooms.
            Every room, stair and the lobby stay reachable for the robot.
  blocked : one corridor that the plan shows open is closed by a full-width barrier.
            Only corridors on a loop are chosen (an alternative exists) and, among them,
            the ones most used by lobby-to-room routes, so the block really matters.

Writes <out>/<floor>_<kind>_s<seed>.sdf, its ground-truth map <..>_gt.yaml and a JSON
manifest. The plan prior does not change: that is the point of the experiment.
"""
import argparse
import json
import math
import os
import random
import sys

import numpy as np
from scipy import ndimage

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from pathsense_core.floors import load_floors  # noqa: E402
from pathsense_core.graph import RouteGraph  # noqa: E402
from pathsense_core.grid import Grid  # noqa: E402
from pathsense_core.sdf_map import Shape, parse_sdf, rasterize, world_to_maps  # noqa: E402

ROBOT_R = 0.30


def reachable_ok(gt_like, targets, seed_xy=(0.0, 0.0), r=ROBOT_R):
    """All targets reachable from the lobby for a disc robot of radius r?"""
    clear = ndimage.distance_transform_edt(gt_like.free()) * gt_like.res
    passable = clear >= r
    lab, _ = ndimage.label(passable)
    r0, c0 = gt_like.world_to_cell(*seed_xy)
    home = lab[r0, c0]
    if home == 0:
        return False, ['lobby']
    bad = []
    k = int(round(0.6 / gt_like.res))
    for name, (x, y) in targets.items():
        rr, cc = gt_like.world_to_cell(x, y)
        win = lab[max(rr - k, 0):rr + k + 1, max(cc - k, 0):cc + k + 1]
        if not (win == home).any():
            bad.append(name)
    return not bad, bad


def box(name, x, y, yaw, sx, sy, h=0.8):
    return Shape(name, 'mismatch_obstacles', 'box', x, y, yaw, sx, sy, 0.0, h)


def add_shapes_to_grid(grid, shapes):
    g = grid.copy()
    occ = rasterize(shapes, grid.res, bounds=grid.extent, margin=0.0)
    # rasterize() snaps its origin; resample by world coordinates
    r, c = np.nonzero(occ.occupied())
    x, y = occ.cell_to_world(r, c)
    rr, cc = g.world_to_cell(x, y)
    ok = g.inside(rr, cc)
    g.data[rr[ok], cc[ok]] = 100
    return g


def sample_on_edges(g, rng, exclude_types=('room', 'lobby', 'stair', 'anchor')):
    edges = [e for e in g.edges.values() if e['length'] > 1.0]
    w = np.array([e['length'] for e in edges])
    e = edges[rng.choice(len(edges), p=w / w.sum())]
    pl = np.asarray(e['polyline'])
    seg = np.hypot(*np.diff(pl, axis=0).T)
    s = rng.uniform(0, seg.sum())
    i = min(int(np.searchsorted(np.cumsum(seg), s)), len(seg) - 1)
    t = (s - (np.cumsum(seg)[i] - seg[i])) / max(seg[i], 1e-9)
    p = pl[i] + t * (pl[i + 1] - pl[i])
    heading = math.atan2(*(pl[i + 1] - pl[i])[::-1])
    return p, heading


def make_clutter(prior, gt, graph, targets, n, rng, max_tries=4000):
    shapes, grid = [], gt
    clear = ndimage.distance_transform_edt(gt.free()) * gt.res
    tries = 0
    while len(shapes) < n and tries < max_tries:
        tries += 1
        (x, y), heading = sample_on_edges(graph, rng)
        cl = clear[gt.world_to_cell(x, y)]
        if cl < 0.8:
            continue
        lateral = rng.uniform(-1, 1) * max(cl - 0.6, 0.0)
        x += -math.sin(heading) * lateral
        y += math.cos(heading) * lateral
        if math.hypot(x, y) < 2.0 or any(math.hypot(x - tx, y - ty) < 1.0 for tx, ty in targets.values()):
            continue
        sx, sy = rng.uniform(0.4, 0.9), rng.uniform(0.4, 0.9)
        s = box(f'mismatch_clutter_{len(shapes)}', x, y, rng.uniform(-math.pi, math.pi), sx, sy)
        cand = add_shapes_to_grid(grid, [s])
        # do not overlap walls or other boxes
        before = grid.occupied().sum()
        if cand.occupied().sum() - before < 0.8 * (sx * sy) / grid.res ** 2:
            continue
        ok, _ = reachable_ok(cand, targets)
        if not ok:
            continue
        shapes.append(s)
        grid = cand
    return shapes, grid


def edge_usage(graph, rooms):
    use = {}
    for r in rooms:
        p, _ = graph.route('lobby', r, weight='length')
        for a, b in zip(p or [], (p or [])[1:]):
            k = frozenset((a, b))
            use[k] = use.get(k, 0) + 1
    return use


def on_cycle(graph, key):
    a, b = tuple(key)
    graph.blocked.add(key)
    best, _ = graph.dijkstra(a, weight='length')
    graph.blocked.discard(key)
    return b in best


def make_blocked(prior, gt, graph, targets, rng, n_blocks=1):
    rooms = [n for n, v in graph.nodes.items() if v['type'] == 'room']
    use = edge_usage(graph, rooms)
    clear = ndimage.distance_transform_edt(prior.free()) * prior.res
    cands = []
    for key, u in sorted(use.items(), key=lambda kv: -kv[1]):
        e = graph.edges[key]
        types = {graph.nodes[e['a']]['type'], graph.nodes[e['b']]['type']}
        if e['length'] < 2.0 or types & {'room', 'lobby', 'stair'} or not on_cycle(graph, key):
            continue
        cands.append((key, u))
        if len(cands) >= 6:
            break
    rng.shuffle(cands)
    shapes, grid = [], gt
    for key, u in cands:
        e = graph.edges[key]
        pl = np.asarray(e['polyline'])
        mid = pl[len(pl) // 2]
        j = max(1, min(len(pl) - 2, len(pl) // 2))
        d = pl[j + 1] - pl[j - 1]
        heading = math.atan2(d[1], d[0])
        cl = clear[prior.world_to_cell(*mid)]
        width = 2 * cl + 0.4                  # wall to wall, overlapping both walls
        s = box(f'mismatch_block_{len(shapes)}', mid[0], mid[1], heading, 0.3, width, h=1.2)
        cand = add_shapes_to_grid(grid, [s])
        ok, _ = reachable_ok(cand, targets)
        if ok:
            shapes.append(s)
            grid = cand
            if len(shapes) >= n_blocks:
                break
    return shapes, grid, [list(map(str, tuple(k))) for k, _ in cands]


def write_world(src, dst, shapes, kind):
    txt = open(src).read()
    parts = [f'    <model name="mismatch_obstacles">\n      <static>true</static>\n      <link name="link">\n']
    for s in shapes:
        pose = f'{s.x:.3f} {s.y:.3f} {(s.zmin + s.zmax) / 2:.3f} 0 0 {s.yaw:.4f}'
        size = f'{s.sx:.3f} {s.sy:.3f} {s.zmax - s.zmin:.3f}'
        colour = '0.95 0.45 0.05 1' if kind == 'clutter' else '0.85 0.1 0.1 1'
        parts.append(f'        <collision name="{s.name}_c"><pose>{pose}</pose><geometry><box><size>{size}</size>'
                     f'</box></geometry></collision>\n'
                     f'        <visual name="{s.name}_v"><pose>{pose}</pose><geometry><box><size>{size}</size>'
                     f'</box></geometry><material><ambient>{colour}</ambient><diffuse>{colour}</diffuse>'
                     f'</material></visual>\n')
    parts.append('      </link>\n    </model>\n')
    i = txt.rfind('</world>')
    with open(dst, 'w') as f:
        f.write(txt[:i] + ''.join(parts) + '  ' + txt[i:])


def make_variant(fl, kind, seed, n, out):
    rng = np.random.default_rng(seed)
    random.seed(seed)
    prior = Grid.load(fl['prior_map'])
    gt = Grid.load(fl['gt_map'])
    graph = RouteGraph.load(fl['auto_graph'])
    targets = {k: (v['x'], v['y']) for k, v in graph.nodes.items() if v['type'] in ('room', 'stair')}
    ok, bad = reachable_ok(gt, targets)
    if not ok:
        print(f'  note: already unreachable in the original world: {bad}')
        targets = {k: v for k, v in targets.items() if k not in bad}
    extra = {}
    if kind == 'clutter':
        shapes, _ = make_clutter(prior, gt, graph, targets, n, rng)
    elif kind == 'blocked':
        shapes, _, cands = make_blocked(prior, gt, graph, targets, rng)
        extra['candidate_edges'] = cands
    elif kind == 'none':
        shapes = []
    else:
        raise SystemExit(f'unknown kind {kind}')
    name = f'{fl["name"]}_{kind}_s{seed}'
    os.makedirs(out, exist_ok=True)
    world = os.path.join(out, name + '.sdf')
    write_world(fl['world'], world, shapes, kind)
    _, gt_new = world_to_maps(world)
    gt_path = os.path.join(out, name + '_gt.yaml')
    gt_new.save(gt_path, f'GROUND TRUTH of {name}.sdf (make_variants.py)')
    man = {'floor': fl['name'], 'kind': kind, 'seed': seed, 'world': world, 'gt_map': gt_path,
           'prior_map': fl['prior_map'], 'graph': fl['auto_graph'],
           'objects': [{'name': s.name, 'x': round(s.x, 3), 'y': round(s.y, 3), 'yaw': round(s.yaw, 4),
                        'sx': round(s.sx, 3), 'sy': round(s.sy, 3)} for s in shapes], **extra}
    json.dump(man, open(os.path.join(out, name + '.json'), 'w'), indent=1)
    print(f'{name}: {len(shapes)} object(s) -> {world}')
    return man


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--floor')
    ap.add_argument('--all', action='store_true', help='every floor, clutter + blocked')
    ap.add_argument('--kind', default='clutter', choices=['clutter', 'blocked', 'none'])
    ap.add_argument('--n', type=int, default=12, help='number of clutter boxes')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--seeds', type=int, nargs='*')
    ap.add_argument('--out', default=os.path.expanduser('~/pathsense_experiments/worlds'))
    a = ap.parse_args()
    cfg = load_floors()
    floors = cfg['floors'] if a.all else [cfg['by_name'][a.floor]]
    kinds = ['clutter', 'blocked'] if a.all else [a.kind]
    for fl in floors:
        for kind in kinds:
            for seed in a.seeds or [a.seed]:
                make_variant(fl, kind, seed, a.n, a.out)


if __name__ == '__main__':
    main()
