"""Generate a floor's route graph from its plan-prior map (no hand drawing)."""
import time

from .graph import RouteGraph
from .sdf_map import stair_landings
from .skeleton import attach_point, skeleton_graph


def build_floor_graph(prior, places, stairs=None, r_min=0.30, seed_xy=(0.0, 0.0)):
    """prior: plan-prior Grid. places: {name: (x, y, type)} for the lobby and room labels
    (on a real plan these come from room detection / OCR; here from the room nodes of the
    hand graph). stairs: {stair_id: {'approach': (x, y), 'heading': yaw}} or None.

    Returns (graph, info). Places that cannot see any skeleton point are listed in info.
    """
    t0 = time.perf_counter()
    g = skeleton_graph(prior, seed_xy, r_min=r_min)
    t_skel = time.perf_counter() - t0
    clearance = g.clearance
    failed = []
    for name, (x, y, kind) in places.items():
        if attach_point(g, prior, clearance, name, x, y, kind) is None:
            failed.append(name)
    for sid, s in (stairs or {}).items():
        ax, ay = s['approach']
        if attach_point(g, prior, clearance, f'stair_{sid}', ax, ay, 'stair', heading=s['heading']) is None:
            failed.append(f'stair_{sid}')
    info = {'skeleton_time_s': t_skel, 'total_time_s': time.perf_counter() - t0, 'unattached': failed,
            'nodes': len(g.nodes), 'edges': len(g.edges), 'loops': g.cyclomatic_number()}
    return g, info


def places_from_hand_graph(path):
    hand = RouteGraph.load(path)
    return {n: (v['x'], v['y'], v['type']) for n, v in hand.nodes.items() if v['type'] in ('room', 'lobby')}


def stairs_from_world(sdf_path):
    return stair_landings(sdf_path)
