"""Topological route graph: loading, risk weighting, shortest routes and room tours.

Graph YAML format (both the hand-made graphs and the generated ones):

    nodes:
      "lobby": {x: 0.0, y: 0.0, type: lobby}       # type: lobby|corridor|door|room|junction|end|stair|anchor
    edges:
      - ["lobby", "J1"]                             # straight edge, or
      - {a: "J1", b: "J2", polyline: [[x, y], ...]} # edge that follows a skeleton curve
"""
import heapq
import math

import yaml

ROOM_TYPES = ('room', 'lobby')


class RouteGraph:
    def __init__(self):
        self.nodes = {}       # id -> dict(x, y, type, ...)
        self.edges = {}       # frozenset({a, b}) -> dict(a, b, polyline, length, cost, ...)
        self.adj = {}         # id -> set(neighbour ids)
        self.blocked = set()  # frozensets of edges that are temporarily unusable
        self.risk_lambda = 0.0

    # ------------------------------------------------------------ building
    def add_node(self, n, x, y, type='corridor', **extra):
        n = str(n)
        self.nodes[n] = {'x': float(x), 'y': float(y), 'type': type, **extra}
        self.adj.setdefault(n, set())
        return n

    def add_edge(self, a, b, polyline=None, **extra):
        a, b = str(a), str(b)
        if a == b:
            return None
        key = frozenset((a, b))
        if polyline is None:
            polyline = [self.xy(a), self.xy(b)]
        polyline = [tuple(map(float, p)) for p in polyline]
        # store the polyline in the a -> b direction
        if math.dist(polyline[0], self.xy(a)) > math.dist(polyline[-1], self.xy(a)):
            polyline = polyline[::-1]
        length = sum(math.dist(p, q) for p, q in zip(polyline, polyline[1:]))
        old = self.edges.get(key)
        if old is not None and old['length'] <= length:
            return key            # keep the shorter of two parallel edges
        self.edges[key] = {'a': a, 'b': b, 'polyline': polyline, 'length': length,
                           'cost': length, **extra}
        self.adj[a].add(b)
        self.adj[b].add(a)
        return key

    def remove_edge(self, a, b):
        key = frozenset((a, b))
        if key in self.edges:
            del self.edges[key]
            self.adj[a].discard(b)
            self.adj[b].discard(a)

    def remove_node(self, n):
        for m in list(self.adj.get(n, ())):
            self.remove_edge(n, m)
        self.adj.pop(n, None)
        self.nodes.pop(n, None)

    # ------------------------------------------------------------ I/O
    @classmethod
    def load(cls, path):
        g = cls()
        d = yaml.safe_load(open(path))
        for n, v in d['nodes'].items():
            v = dict(v)
            g.add_node(n, v.pop('x'), v.pop('y'), v.pop('type', 'corridor'), **v)
        for e in d['edges']:
            if isinstance(e, dict):
                g.add_edge(e['a'], e['b'], e.get('polyline'))
            else:
                g.add_edge(e[0], e[1])
        return g

    def save(self, path, header=None, polyline_step=0.5):
        nodes = {n: {'x': round(v['x'], 3), 'y': round(v['y'], 3), 'type': v['type']}
                 for n, v in self.nodes.items()}
        edges = []
        for e in self.edges.values():
            pl = e['polyline']
            if len(pl) <= 2:
                edges.append([e['a'], e['b']])
            else:
                edges.append({'a': e['a'], 'b': e['b'],
                              'polyline': [[round(x, 2), round(y, 2)] for x, y in thin(pl, polyline_step)]})
        with open(path, 'w') as f:
            if header:
                for line in header.strip().splitlines():
                    f.write(f'# {line}\n')
            yaml.safe_dump({'nodes': nodes, 'edges': edges}, f, default_flow_style=None,
                           sort_keys=False, width=200)

    # ------------------------------------------------------------ queries
    def xy(self, n):
        v = self.nodes[n]
        return v['x'], v['y']

    def rooms(self):
        return sorted(n for n, v in self.nodes.items() if v['type'] == 'room')

    def nearest(self, x, y, kinds=None, exclude=()):
        cands = [n for n, v in self.nodes.items()
                 if (kinds is None or v['type'] in kinds) and n not in exclude and self.adj.get(n)]
        return min(cands, key=lambda n: math.hypot(self.nodes[n]['x'] - x, self.nodes[n]['y'] - y))

    def edge(self, a, b):
        return self.edges[frozenset((a, b))]

    def weight(self, a, b, weight='cost'):
        return self.edge(a, b)[weight]

    def is_tree(self):
        return len(self.edges) == len(self.nodes) - self.n_components()

    def n_components(self):
        seen, k = set(), 0
        for s in self.nodes:
            if s in seen:
                continue
            k += 1
            stack = [s]
            while stack:
                u = stack.pop()
                if u in seen:
                    continue
                seen.add(u)
                stack.extend(self.adj[u] - seen)
        return k

    def cyclomatic_number(self):
        """Number of independent loops = number of real route alternatives."""
        return len(self.edges) - len(self.nodes) + self.n_components()

    # ------------------------------------------------------------ risk
    def apply_risk(self, field, lam):
        """Set every edge's cost to the risk-weighted length (see risk.py)."""
        self.risk_lambda = lam
        for e in self.edges.values():
            e.update(field.integrate(e['polyline'], lam))
        return self

    # ------------------------------------------------------------ search
    def dijkstra(self, start, weight='cost'):
        best, prev = {start: 0.0}, {}
        pq = [(0.0, start)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > best.get(u, math.inf):
                continue
            for v in self.adj[u]:
                key = frozenset((u, v))
                if key in self.blocked:
                    continue
                nd = d + self.edges[key][weight]
                if nd < best.get(v, math.inf):
                    best[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        return best, prev

    def astar(self, start, goal, weight='cost'):
        """A* with the straight-line heuristic (admissible: every weight >= its length)."""
        gx, gy = self.xy(goal)
        h = lambda n: math.hypot(self.nodes[n]['x'] - gx, self.nodes[n]['y'] - gy)
        best, prev, expanded = {start: 0.0}, {}, 0
        pq = [(h(start), 0.0, start)]
        closed = set()
        while pq:
            _, d, u = heapq.heappop(pq)
            if u in closed:
                continue
            closed.add(u)
            expanded += 1
            if u == goal:
                break
            for v in self.adj[u]:
                key = frozenset((u, v))
                if key in self.blocked or v in closed:
                    continue
                nd = d + self.edges[key][weight]
                if nd < best.get(v, math.inf):
                    best[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd + h(v), nd, v))
        if goal not in best:
            return None, math.inf, expanded
        path = [goal]
        while path[-1] != start:
            path.append(prev[path[-1]])
        return path[::-1], best[goal], expanded

    def route(self, start, goal, weight='cost'):
        path, cost, _ = self.astar(start, goal, weight)
        return path, cost

    def route_stats(self, path):
        """Length, cost, mean risk and minimum clearance of a node path."""
        if not path or len(path) < 2:
            return {'length': 0.0, 'cost': 0.0, 'mean_risk': 0.0, 'min_clearance': math.inf, 'hops': 0}
        es = [self.edge(a, b) for a, b in zip(path, path[1:])]
        L = sum(e['length'] for e in es)
        return {'length': L, 'cost': sum(e['cost'] for e in es),
                'mean_risk': sum(e.get('mean_risk', 0.0) * e['length'] for e in es) / max(L, 1e-9),
                'min_clearance': min(e.get('min_clearance', math.inf) for e in es),
                'hops': len(es)}

    def route_polyline(self, path):
        """Dense (x, y) polyline of a node path, following the edges' curves."""
        out = []
        for a, b in zip(path, path[1:]):
            e = self.edge(a, b)
            pl = e['polyline'] if e['a'] == a else e['polyline'][::-1]
            out.extend(pl if not out else pl[1:])
        return out or [self.xy(path[0])]

    def waypoints(self, path, spacing=2.5):
        """Poses for Nav2 NavigateThroughPoses: every node, plus points along long curved
        edges so the grid planner follows the chosen corridor instead of another one."""
        out = []
        for a, b in zip(path, path[1:]):
            e = self.edge(a, b)
            pl = e['polyline'] if e['a'] == a else e['polyline'][::-1]
            out.extend(thin(pl, spacing)[1:])
        return out

    def key_waypoints(self, path, tolerance=0.4, max_spacing=8.0, min_spacing=1.0):
        """Few poses for Nav2 NavigateThroughPoses: the corners of the route.

        The route polyline is simplified (Douglas-Peucker) so the straight lines between the
        kept points stay within `tolerance` m of the chosen corridor; long legs are split so
        no two poses are more than `max_spacing` apart. Far fewer poses than `waypoints()`,
        so the grid planner (which replans every segment once per second) stays cheap."""
        pl = self.route_polyline(path)
        if len(pl) < 2:
            return list(pl[1:])
        keep = simplify_polyline(pl, tolerance)
        out = []
        for p, q in zip(keep, keep[1:]):
            n = max(1, math.ceil(math.dist(p, q) / max_spacing))
            for k in range(1, n + 1):
                out.append((p[0] + (q[0] - p[0]) * k / n, p[1] + (q[1] - p[1]) * k / n))
        # drop poses crowded together (except the goal)
        res = []
        for pt in out[:-1]:
            if math.dist(pt, res[-1] if res else pl[0]) >= min_spacing:
                res.append(pt)
        if res and math.dist(res[-1], out[-1]) < min_spacing:
            res.pop()
        return res + [out[-1]]

    def tour_order(self, rooms, start='lobby', weight='cost'):
        """Nearest neighbour + 2-opt on graph distances, closed back to start."""
        pts = [start] + list(rooms)
        D = {p: self.dijkstra(p, weight)[0] for p in pts}
        order, left = [start], set(rooms)
        while left:
            nxt = min(left, key=lambda r: D[order[-1]].get(r, 1e9))
            order.append(nxt)
            left.remove(nxt)

        def length(o):
            return sum(D[o[i]].get(o[i + 1], 1e9) for i in range(len(o) - 1)) + D[o[-1]].get(start, 1e9)
        best, improved = length(order), True
        while improved:
            improved = False
            for i in range(1, len(order) - 1):
                for k in range(i + 1, len(order)):
                    new = order[:i] + order[i:k + 1][::-1] + order[k + 1:]
                    L = length(new)
                    if L < best - 1e-6:
                        order, best, improved = new, L, True
        return order[1:], best

    def nearest_edge(self, x, y):
        """Edge (a, b) whose polyline passes closest to (x, y)."""
        best, arg = math.inf, None
        for e in self.edges.values():
            pl = e['polyline']
            for p, q in zip(pl, pl[1:]):
                d = point_segment_distance((x, y), p, q)
                if d < best:
                    best, arg = d, (e['a'], e['b'])
        return arg, best


def point_segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def simplify_polyline(pl, tol):
    """Douglas-Peucker: keep the points needed to stay within `tol` of the polyline."""
    pl = [tuple(p) for p in pl]
    keep = [False] * len(pl)
    keep[0] = keep[-1] = True
    stack = [(0, len(pl) - 1)]
    while stack:
        i, j = stack.pop()
        if j <= i + 1:
            continue
        d, k = max((point_segment_distance(pl[m], pl[i], pl[j]), m) for m in range(i + 1, j))
        if d > tol:
            keep[k] = True
            stack += [(i, k), (k, j)]
    return [p for p, f in zip(pl, keep) if f]


def thin(polyline, step):
    """Keep the first and last point and points about `step` metres apart."""
    if len(polyline) <= 2:
        return list(polyline)
    out, acc = [polyline[0]], 0.0
    for p, q in zip(polyline, polyline[1:]):
        acc += math.dist(p, q)
        if acc >= step:
            out.append(q)
            acc = 0.0
    if out[-1] != polyline[-1]:
        if len(out) > 1 and math.dist(out[-1], polyline[-1]) < 0.3 * step:
            out[-1] = polyline[-1]
        else:
            out.append(polyline[-1])
    return out
