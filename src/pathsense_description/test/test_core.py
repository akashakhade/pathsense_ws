"""Unit tests for pathsense_core (no ROS needed):  python3 -m pytest test/ -q"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from pathsense_core.grid import FREE, OCC, UNKNOWN, Grid  # noqa: E402
from pathsense_core.graph import RouteGraph  # noqa: E402
from pathsense_core.risk import RiskField  # noqa: E402
from pathsense_core.skeleton import attach_point, skeleton_graph  # noqa: E402
from pathsense_core.multifloor import Building  # noqa: E402
from pathsense_core import fusion, metrics  # noqa: E402

PKG = os.path.join(os.path.dirname(__file__), '..')


def loop_world(res=0.05):
    """20 x 12 m room with a central block: a SHORT NARROW corridor (0.9 m) below the block
    and a LONGER WIDE corridor (3 m) above it. Start on the left, goal on the right."""
    nx, ny = int(20 / res), int(12 / res)
    d = np.full((ny, nx), FREE, np.int8)
    d[:2, :] = d[-2:, :] = OCC
    d[:, :2] = d[:, -2:] = OCC
    # central block from x=5..15, y=1.0+0.9 .. 12-3.0-0.1
    x0, x1 = int(5 / res), int(15 / res)
    y0, y1 = int((0.1 + 0.9) / res), int((12 - 0.1 - 3.0) / res)
    d[y0:y1, x0:x1] = OCC
    return Grid(d, res, (0.0, 0.0))


def test_grid_roundtrip(tmp_path):
    g = loop_world()
    g.data[5, 5] = UNKNOWN
    p = g.save(str(tmp_path / 'm.yaml'))
    h = Grid.load(p)
    assert h.shape == g.shape
    assert np.array_equal(h.data, g.data)
    assert h.origin == pytest.approx(g.origin)
    r, c = g.world_to_cell(3.0, 4.0)
    x, y = g.cell_to_world(r, c)
    assert abs(x - 3.0) <= g.res and abs(y - 4.0) <= g.res


def test_risk_prefers_wide_corridor():
    g = loop_world()
    sk = skeleton_graph(g, seed_xy=(2.0, 6.0), r_min=0.3)
    assert sk.cyclomatic_number() >= 1, 'the loop around the block must survive'
    attach_point(sk, g, sk.clearance, 'S', 2.5, 2.0, 'room')
    attach_point(sk, g, sk.clearance, 'G', 17.5, 2.0, 'room')
    field = RiskField(g)
    sk.apply_risk(field, lam=0.0)
    plain, _ = sk.route('S', 'G')
    sk.apply_risk(field, lam=2.0)
    risky, _ = sk.route('S', 'G')
    s_plain, s_risk = sk.route_stats(plain), sk.route_stats(risky)
    ys_plain = np.mean([p[1] for p in sk.route_polyline(plain)])
    ys_risk = np.mean([p[1] for p in sk.route_polyline(risky)])
    assert ys_plain < 6.0 < ys_risk, 'plain takes the narrow lower corridor, risk-aware the upper one'
    assert s_risk['length'] > s_plain['length']
    assert s_risk['min_clearance'] > s_plain['min_clearance'] + 0.5


def test_astar_matches_dijkstra_and_blocking():
    g = loop_world()
    sk = skeleton_graph(g, seed_xy=(2.0, 6.0))
    attach_point(sk, g, sk.clearance, 'S', 2.5, 6.0)
    attach_point(sk, g, sk.clearance, 'G', 17.5, 6.0)
    sk.apply_risk(RiskField(g), 0.5)
    best, _ = sk.dijkstra('S')
    path, cost, _ = sk.astar('S', 'G')
    assert cost == pytest.approx(best['G'])
    # block the first edge of the best route that lies on the loop -> a different route exists
    for a, b in zip(path, path[1:]):
        sk.blocked.add(frozenset((a, b)))
        p2, c2 = sk.route('S', 'G')
        if p2 is not None:
            assert c2 >= cost - 1e-9
            assert (a, b) not in zip(p2, p2[1:])
            break
        sk.blocked.clear()
    else:
        pytest.fail('no single-edge block left an alternative route')


def test_hand_graph_loads():
    hand = RouteGraph.load(os.path.join(PKG, 'config', 'college_ground_graph.yaml'))
    assert 'lobby' in hand.nodes and len(hand.rooms()) == 45
    path, cost = hand.route('lobby', hand.rooms()[0], weight='length')
    assert path[0] == 'lobby' and cost > 0


def test_building_routes_over_stairs():
    a, b = RouteGraph(), RouteGraph()
    for g, off in ((a, 0.0), (b, 100.0)):
        g.add_node('lobby', 0 + off, 0, 'lobby')
        g.add_node('stair_S1', 10 + off, 0, 'stair')
        g.add_node('stair_S2', 50 + off, 0, 'stair')
        g.add_node('room', 45 + off, 0, 'room')
        g.add_edge('lobby', 'stair_S1')
        g.add_edge('stair_S1', 'room')
        g.add_edge('room', 'stair_S2')
    bld = Building([('f0', a), ('f1', b)], stair_cost_m=40.0)
    legs, cost = bld.route('f0:lobby', 'f1:room', weight='length')
    stairs = [leg for leg in legs if 'stair' in leg]
    assert len(stairs) == 1 and stairs[0]['stair'] == ('f0:stair_S1', 'f1:stair_S1')
    assert legs[0]['floor'] == 'f0' and legs[-1]['floor'] == 'f1' and legs[-1]['path'][-1] == 'room'
    assert cost == pytest.approx(10 + 40 + 35)


def test_fusion_overrides_prior_with_slam():
    prior = loop_world()
    slam = Grid(np.full(prior.shape, UNKNOWN, np.int8), prior.res, prior.origin)
    # SLAM saw a new obstacle at (3, 6) and that a wall cell at the block edge is actually free
    r, c = prior.world_to_cell(3.0, 6.0)
    slam.data[r - 2:r + 3, c - 2:c + 3] = OCC
    rw, cw = prior.world_to_cell(10.0, 5.0)
    assert prior.data[rw, cw] == OCC
    slam.data[rw, cw] = FREE
    fused = fusion.fuse(prior, slam)
    assert fused.data[r, c] == OCC
    assert fused.data[rw, cw] == FREE
    rr, cc = prior.world_to_cell(17.0, 3.0)
    assert fused.data[rr, cc] == prior.data[rr, cc]          # unseen -> prior kept


def test_alignment_recovers_offset():
    prior = loop_world()
    shifted = fusion.transform_grid(prior, 0.4, -0.3, math.radians(3.0))
    est = fusion.estimate_alignment(prior, shifted, init=(0.0, 0.0, 0.0))
    assert est['x'] == pytest.approx(0.4, abs=0.1)
    assert est['y'] == pytest.approx(-0.3, abs=0.1)
    assert math.degrees(est['yaw']) == pytest.approx(3.0, abs=1.0)


def test_map_metrics_and_trajectory():
    gt = loop_world()
    m = metrics.map_scores(gt, gt)
    assert m['occ_iou'] == pytest.approx(1.0) and m['coverage'] == pytest.approx(1.0)
    traj = np.array([[0.0, 2.5, 6.0], [1.0, 3.5, 6.0], [2.0, 3.5, 7.0]])
    t = metrics.trajectory_stats(traj, RiskField(gt))
    assert t['path_length'] == pytest.approx(2.0)
    assert 0.0 < t['min_clearance'] < 3.0


def test_key_waypoints_are_few_and_end_at_goal():
    g = RouteGraph.load(os.path.join(PKG, 'config', 'auto', 'ground_graph.yaml'))
    path, _ = g.route('lobby', '17')
    full = g.waypoints(path)
    key = g.key_waypoints(path)
    assert len(key) < len(full)
    assert np.allclose(key[-1][:2], full[-1][:2])
    for a, b in zip(key, key[1:]):
        assert math.dist(a[:2], b[:2]) <= 8.0 + 1e-6
