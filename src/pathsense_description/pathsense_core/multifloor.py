"""Multi-floor building graph: one route graph per floor, joined by stair edges.

Each floor keeps its own graph and map frame (floors are NOT assumed to be identical).
A stairwell that appears on two consecutive floors (same stair id, e.g. "Stair05") gives
one stair edge between the stair approach nodes of the two floors:

    G_total = (U_i G_i) U E_stair

A stair edge's cost models the slow, risky climb in stair mode:

    cost(stair) = stair_cost_m + lambda * stair_risk

Routing runs on the combined graph, so a route can pick the stairwell that is best
overall rather than the nearest one. The route is then cut into per-floor legs, with a
stair-mode handover between them.
"""
import math

import yaml

from .graph import RouteGraph

SEP = ':'


def node_id(floor, n):
    return f'{floor}{SEP}{n}'


def split_id(nid):
    floor, n = nid.split(SEP, 1)
    return floor, n


class Building:
    def __init__(self, floors, stair_cost_m=40.0, stair_risk=10.0):
        """floors: ordered list (bottom to top) of (name, RouteGraph).

        Every floor graph must already contain its stair nodes, named 'stair_<id>' with
        type 'stair' (see build_graphs.py)."""
        self.order = [f for f, _ in floors]
        self.floors = dict(floors)
        self.stair_cost_m = stair_cost_m
        self.stair_risk = stair_risk
        self.g = RouteGraph()
        for f, fg in floors:
            for n, v in fg.nodes.items():
                self.g.add_node(node_id(f, n), v['x'], v['y'], v['type'], floor=f)
            for e in fg.edges.values():
                key = self.g.add_edge(node_id(f, e['a']), node_id(f, e['b']), e['polyline'])
                self.g.edges[key].update({k: e[k] for k in ('cost', 'mean_risk', 'min_clearance') if k in e})
        self.stair_edges = []
        for lo, hi in zip(self.order, self.order[1:]):
            s_lo = {n for n, v in self.floors[lo].nodes.items() if v['type'] == 'stair'}
            s_hi = {n for n, v in self.floors[hi].nodes.items() if v['type'] == 'stair'}
            for s in sorted(s_lo & s_hi):
                a, b = node_id(lo, s), node_id(hi, s)
                key = frozenset((a, b))
                # polyline of a stair edge is meaningless across frames; store the endpoints
                self.g.edges[key] = {'a': a, 'b': b, 'polyline': [self.g.xy(a), self.g.xy(b)],
                                     'length': 0.0, 'stair': True}
                self.g.adj[a].add(b)
                self.g.adj[b].add(a)
                self.stair_edges.append((a, b))
        self.set_risk_lambda(0.0)

    def set_risk_lambda(self, lam):
        for a, b in self.stair_edges:
            e = self.g.edge(a, b)
            e['cost'] = self.stair_cost_m + lam * self.stair_risk
            e['length'] = self.stair_cost_m      # "equivalent metres" for the length-only planner

    @classmethod
    def load(cls, path, risk_lambda=None):
        """Load a building YAML (see config/auto/building.yaml)."""
        import os
        d = yaml.safe_load(open(path))
        base = os.path.dirname(os.path.abspath(path))
        floors = []
        for fl in d['floors']:
            gpath = fl['graph'] if os.path.isabs(fl['graph']) else os.path.join(base, fl['graph'])
            floors.append((fl['name'], RouteGraph.load(gpath)))
        b = cls(floors, d.get('stair_cost_m', 40.0), d.get('stair_risk', 10.0))
        b.meta = d
        return b

    def route(self, start, goal, weight='cost'):
        """start/goal are 'floor:node'. Returns (legs, cost); legs is a list of
        {'floor': f, 'path': [node, ...]} and {'stair': (from_id, to_id)} items."""
        path, cost = self.g.route(start, goal, weight)
        if path is None:
            return None, math.inf
        legs, cur = [], None
        for a, b in zip(path, path[1:]):
            fa, na = split_id(a)
            fb, nb = split_id(b)
            if fa != fb:
                if cur:
                    legs.append(cur)
                legs.append({'stair': (a, b), 'from_floor': fa, 'to_floor': fb})
                cur = None
                continue
            if cur is None:
                cur = {'floor': fa, 'path': [na]}
            cur['path'].append(nb)
        if cur:
            legs.append(cur)
        if not legs:
            f, n = split_id(start)
            legs = [{'floor': f, 'path': [n]}]
        return legs, cost
