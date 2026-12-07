"""Evaluation metrics for maps and driven trajectories (all against the ground-truth map)."""
import math

import numpy as np
from scipy import ndimage

from .fusion import warp
from .grid import UNKNOWN

ROBOT_HALF_WIDTH = 0.25      # m, inscribed radius of the folded-arm footprint
ROBOT_CIRCUMRADIUS = 0.37    # m, circumscribed radius


def map_scores(est, gt, tol=0.10):
    """Compare a built map (SLAM / fused / prior) with the ground truth.

    occ_precision: share of map walls that are within `tol` of a real wall
    occ_recall:    share of real walls (inside the building) that the map has, within `tol`
    occ_iou:       exact cell IoU of the occupied sets
    coverage:      share of the real free space that the map knows (free or occupied)
    false_free:    share of real wall cells the map says are free (dangerous errors)
    """
    e = warp(est, (0.0, 0.0, 0.0), gt.origin, gt.shape, gt.res) if (
        est.shape != gt.shape or est.origin != gt.origin or est.res != gt.res) else est
    inside = gt.data != UNKNOWN
    g_occ = gt.occupied() & inside
    e_occ = e.occupied() & inside
    d_to_g = ndimage.distance_transform_edt(~g_occ) * gt.res
    d_to_e = ndimage.distance_transform_edt(~e_occ) * gt.res
    n_e, n_g = e_occ.sum(), g_occ.sum()
    g_free = gt.free()
    return {
        'occ_precision': float((d_to_g[e_occ] <= tol).mean()) if n_e else 0.0,
        'occ_recall': float((d_to_e[g_occ] <= tol).mean()) if n_g else 0.0,
        'occ_iou': float((g_occ & e_occ).sum() / max((g_occ | e_occ).sum(), 1)),
        'coverage': float((e.data[g_free] != UNKNOWN).mean()) if g_free.any() else 0.0,
        'false_free': float((e.data[g_occ] == 0).mean()) if n_g else 0.0,
    }


def trajectory_stats(traj, gt_field, near_miss=0.30):
    """traj: array of rows (t, x, y). gt_field: RiskField built on the GROUND-TRUTH map.

    min_clearance is the distance from the robot centre to the nearest real obstacle;
    below ROBOT_HALF_WIDTH the body has (almost certainly) touched something.
    """
    traj = np.asarray(traj, dtype=np.float64)
    if len(traj) < 2:
        return {'path_length': 0.0, 'duration': 0.0, 'min_clearance': math.nan,
                'mean_clearance': math.nan, 'time_near': 0.0, 'mean_risk': math.nan, 'contact': False}
    seg = np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 2]))
    dt = np.diff(traj[:, 0])
    cl = gt_field.clearance_at(traj[:, 1], traj[:, 2])
    rk = gt_field.risk_at(traj[:, 1], traj[:, 2])
    near = cl[1:] < near_miss
    return {
        'path_length': float(seg.sum()),
        'duration': float(traj[-1, 0] - traj[0, 0]),
        'min_clearance': float(cl.min()),
        'mean_clearance': float(cl.mean()),
        'time_near': float(dt[near].sum()),
        'mean_risk': float(np.average(rk[1:], weights=np.maximum(seg, 1e-9))) if seg.sum() > 0 else float(rk.mean()),
        'contact': bool(cl.min() < ROBOT_HALF_WIDTH),
    }


def summarize(values):
    v = np.asarray([x for x in values if x is not None and not (isinstance(x, float) and math.isnan(x))],
                   dtype=np.float64)
    if len(v) == 0:
        return {'n': 0, 'mean': math.nan, 'std': math.nan, 'median': math.nan}
    return {'n': int(len(v)), 'mean': float(v.mean()), 'std': float(v.std(ddof=1)) if len(v) > 1 else 0.0,
            'median': float(np.median(v))}
