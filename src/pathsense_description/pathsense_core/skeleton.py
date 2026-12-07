"""Build a topological route graph from an occupancy grid (Algorithm 2 of the paper).

1. Skeletonise the free space; keep only skeleton pixels where the robot fits
   (clearance >= r_min). The skeleton runs along corridor centre lines, as far from
   the walls as possible.
2. Skeleton pixels with 3+ neighbours are junctions, pixels with 1 neighbour are
   dead ends. Touching junction pixels are merged into one node.
3. Every remaining skeleton segment between two nodes becomes an edge that keeps the
   segment's pixels as its polyline (true corridor length, not a straight line).
4. Short dead-end spurs (skeleton noise) are pruned and chains of degree-2 nodes are
   merged.
5. Named places (room labels, the lobby, stair approach points) are attached to the
   nearest skeleton point they can see in a straight line, splitting an edge if needed.
"""
import math

import numpy as np
from scipy import ndimage
from skimage.morphology import skeletonize

from .graph import RouteGraph
from .risk import line_of_sight

N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def skeleton_graph(grid, seed_xy=(0.0, 0.0), r_min=0.30, spur_len=1.0, smooth=0.10):
    res = grid.res
    free = grid.free()
    if smooth > 0:
        k = max(1, int(round(smooth / res)))
        free = ndimage.binary_opening(free, structure=np.ones((2 * k + 1, 2 * k + 1), bool))
    clearance = ndimage.distance_transform_edt(grid.free()) * res
    skel = skeletonize(free) & (clearance >= r_min)

    nb = ndimage.convolve(skel.astype(np.int32), np.ones((3, 3), np.int32), mode='constant') - 1
    node_pix = skel & ((nb >= 3) | (nb <= 1))
    node_lab, n_nodes = ndimage.label(node_pix, structure=np.ones((3, 3)))
    seg_pix = skel & ~node_pix
    seg_lab, n_segs = ndimage.label(seg_pix, structure=np.ones((3, 3)))

    g = RouteGraph()
    centres = ndimage.center_of_mass(node_pix, node_lab, range(1, n_nodes + 1))
    sizes = ndimage.sum(node_pix, node_lab, range(1, n_nodes + 1))
    node_rc = {}
    for i, (cr, cc) in enumerate(centres, 1):
        rr, cc_ = np.nonzero(node_lab == i) if sizes[i - 1] > 1 else (np.array([int(cr)]), np.array([int(cc)]))
        j = int(np.argmin((rr - cr) ** 2 + (cc_ - cc) ** 2))
        r, c = int(rr[j]), int(cc_[j])
        node_rc[i] = (r, c)
        x, y = grid.cell_to_world(r, c)
        deg = nb[r, c]
        g.add_node(f'n{i}', float(x), float(y), 'junction' if deg >= 3 or sizes[i - 1] > 1 else 'end')

    # segments -> edges
    seg_objs = ndimage.find_objects(seg_lab)
    ny, nx = grid.shape
    for s in range(1, n_segs + 1):
        sl = seg_objs[s - 1]
        r0, c0 = max(sl[0].start - 1, 0), max(sl[1].start - 1, 0)
        r1, c1 = min(sl[0].stop + 1, ny), min(sl[1].stop + 1, nx)
        sub_seg = seg_lab[r0:r1, c0:c1] == s
        rr, cc = np.nonzero(sub_seg)
        pix = set(zip((rr + r0).tolist(), (cc + c0).tolist()))
        touch = ndimage.binary_dilation(sub_seg, structure=np.ones((3, 3), bool))
        ends = [int(v) for v in np.unique(node_lab[r0:r1, c0:c1][touch]) if v > 0]
        ordered = _trace(pix)
        if len(ends) == 0:
            # closed ring with no junction (e.g. a corridor around a block): keep it as two edges
            pr = np.array([p[0] for p in ordered])
            pc = np.array([p[1] for p in ordered])
            xs, ys = grid.cell_to_world(pr, pc)
            poly = list(zip(xs.tolist(), ys.tolist()))
            if len(poly) < 8:
                continue
            m = len(poly) // 2
            u = g.add_node(f'ring{s}_a', *poly[0], 'corridor')
            v = g.add_node(f'ring{s}_b', *poly[m], 'corridor')
            _add_segment(g, u, v, poly[:m + 1], f'ring{s}_1')
            _add_segment(g, v, u, poly[m:] + [poly[0]], f'ring{s}_2')
            continue
        a = ends[0]
        b = ends[1] if len(ends) > 1 else a
        ar, ac = node_rc[a]
        if (ordered[0][0] - ar) ** 2 + (ordered[0][1] - ac) ** 2 > (ordered[-1][0] - ar) ** 2 + (ordered[-1][1] - ac) ** 2:
            ordered = ordered[::-1]
        pr = np.array([p[0] for p in ordered])
        pc = np.array([p[1] for p in ordered])
        xs, ys = grid.cell_to_world(pr, pc)
        poly = [g.xy(f'n{a}')] + list(zip(xs.tolist(), ys.tolist())) + [g.xy(f'n{b}')]
        if a == b:
            # a loop that leaves and re-enters the same junction
            _add_segment(g, f'n{a}', f'n{a}', poly, f'n{a}_loop{s}')
        else:
            _add_segment(g, f'n{a}', f'n{b}', poly, f'seg{s}')
            for extra in ends[2:]:     # rare: segment touching 3+ junction blobs
                g.add_edge(f'n{a}', f'n{extra}')

    # junction blobs that touch each other directly (no segment pixels in between)
    for i, (r, c) in node_rc.items():
        for dr, dc in N8:
            rr_, cc_ = r + dr, c + dc
            if 0 <= rr_ < ny and 0 <= cc_ < nx and node_lab[rr_, cc_] not in (0, i):
                g.add_edge(f'n{i}', f'n{node_lab[rr_, cc_]}')

    keep_component(g, *seed_xy)
    simplify(g, spur_len)
    rename(g)
    g.clearance = clearance
    return g


def _add_segment(g, a, b, poly, tag):
    """Add a curved edge a-b. RouteGraph holds one edge per node pair, so a second,
    different corridor between the same nodes (a loop round a pillar or a block) is split
    with extra nodes instead of being dropped."""
    if a != b and frozenset((a, b)) not in g.edges:
        g.add_edge(a, b, poly)
        return
    if len(poly) < 4:
        return
    if a == b:                        # self-loop: needs two intermediate nodes
        i, j = len(poly) // 3, 2 * len(poly) // 3
        u = g.add_node(f'{tag}_1', *poly[i], 'corridor')
        v = g.add_node(f'{tag}_2', *poly[j], 'corridor')
        g.add_edge(a, u, poly[:i + 1])
        g.add_edge(u, v, poly[i:j + 1])
        g.add_edge(v, b, poly[j:])
        return
    m = len(poly) // 2
    mid = g.add_node(f'{tag}_mid', *poly[m], 'corridor')
    g.add_edge(a, mid, poly[:m + 1])
    g.add_edge(mid, b, poly[m:])


def _trace(pix):
    """Order the pixels of a thin skeleton segment from one end to the other."""
    pix = set(pix)
    nbrs = {p: [(p[0] + dr, p[1] + dc) for dr, dc in N8 if (p[0] + dr, p[1] + dc) in pix] for p in pix}
    start = min(pix, key=lambda p: (len(nbrs[p]), p))
    out, seen, cur = [start], {start}, start
    while True:
        nxt = [q for q in nbrs[cur] if q not in seen]
        if not nxt:
            break
        # prefer 4-neighbours so the walk does not skip pixels on diagonal steps
        nxt.sort(key=lambda q: abs(q[0] - cur[0]) + abs(q[1] - cur[1]))
        cur = nxt[0]
        seen.add(cur)
        out.append(cur)
    if len(out) < len(pix):                 # branchy leftovers: append in nearest order
        rest = pix - seen
        while rest:
            q = min(rest, key=lambda p: (p[0] - out[-1][0]) ** 2 + (p[1] - out[-1][1]) ** 2)
            out.append(q)
            rest.discard(q)
    return out


def keep_component(g, x, y):
    start = g.nearest(x, y)
    seen, stack = set(), [start]
    while stack:
        u = stack.pop()
        if u in seen:
            continue
        seen.add(u)
        stack.extend(g.adj[u] - seen)
    for n in list(g.nodes):
        if n not in seen:
            g.remove_node(n)


def simplify(g, spur_len, protected=()):
    changed = True
    while changed:
        changed = False
        for n in list(g.nodes):
            if n not in g.nodes or n in protected:
                continue
            nbrs = sorted(g.adj[n])          # sorted: set order changes between Python runs
            if len(nbrs) == 1 and g.edge(n, nbrs[0])['length'] < spur_len and len(g.adj[nbrs[0]]) >= 3:
                g.remove_node(n)
                changed = True
            elif len(nbrs) == 2 and nbrs[0] != nbrs[1]:
                a, b = nbrs
                ea, eb = g.edge(a, n), g.edge(n, b)
                pa = ea['polyline'] if ea['a'] == a else ea['polyline'][::-1]
                pb = eb['polyline'] if eb['a'] == n else eb['polyline'][::-1]
                if frozenset((a, b)) in g.edges:
                    continue              # would create a parallel edge; keep the node
                g.remove_node(n)
                g.add_edge(a, b, pa + pb[1:])
                changed = True
            elif len(nbrs) == 0 and len(g.nodes) > 1:
                g.remove_node(n)
                changed = True
    for n, v in g.nodes.items():
        if v['type'] in ('junction', 'end', 'corridor'):
            v['type'] = 'junction' if len(g.adj[n]) >= 3 else 'end' if len(g.adj[n]) == 1 else 'corridor'


def rename(g):
    mapping = {n: f'J{i}' for i, n in enumerate(sorted(g.nodes, key=lambda n: (g.nodes[n]['y'], g.nodes[n]['x'])), 1)}
    nodes, edges = g.nodes, list(g.edges.values())
    g.nodes, g.edges, g.adj = {}, {}, {}
    for n, v in nodes.items():
        v = dict(v)
        g.add_node(mapping[n], v.pop('x'), v.pop('y'), v.pop('type'), **v)
    for e in edges:
        g.add_edge(mapping[e['a']], mapping[e['b']], e['polyline'])


def attach_point(g, grid, clearance, name, x, y, type='room', min_clearance=0.25, max_checks=400, **extra):
    """Add node `name` at (x, y) and link it to the nearest visible skeleton point.

    Returns the id of the skeleton node it was linked to, or None if nothing is visible.
    """
    pts, refs = [], []
    for key, e in g.edges.items():
        for i, p in enumerate(e['polyline']):
            pts.append(p)
            refs.append((key, i))
    if not pts:
        return None
    P = np.asarray(pts)
    d = np.hypot(P[:, 0] - x, P[:, 1] - y)
    g.add_node(name, x, y, type, **extra)
    # lexsort: nearest first, ties broken by position, so the result never depends on edge order
    for j in np.lexsort((P[:, 1].round(3), P[:, 0].round(3), d.round(4)))[:max_checks]:
        if not line_of_sight(grid, clearance, (x, y), tuple(P[j]), min_clearance):
            continue
        key, i = refs[j]
        e = g.edges[key]
        pl = e['polyline']
        if i == 0 or i == len(pl) - 1 or math.dist(pl[i], pl[0]) < 0.3 or math.dist(pl[i], pl[-1]) < 0.3:
            anchor = e['a'] if math.dist(pl[i], pl[0]) <= math.dist(pl[i], pl[-1]) else e['b']
        else:
            anchor = g.add_node(f'{name}_link', pl[i][0], pl[i][1], 'anchor')
            a, b = e['a'], e['b']
            g.remove_edge(a, b)
            g.add_edge(a, anchor, pl[:i + 1])
            g.add_edge(anchor, b, pl[i:])
        g.add_edge(name, anchor)
        return anchor
    g.remove_node(name)
    return None
