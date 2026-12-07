"""Plan-prior / SLAM map alignment and fusion.

Frames: SLAM Toolbox publishes its map in the `map` frame, which is the frame Nav2 drives
in. The plan prior has its own frame. T = (x, y, yaw) maps prior coordinates into the
SLAM frame:   p_slam = R(yaw) p_prior + (x, y).
In the PathSense simulation the robot spawns at the plan's lobby (0, 0, 0), so the true
T is the identity; estimate_alignment() recovers it from data for the real robot and
reports how well the maps agree.

Fusion rule, per cell of the fused map (in the SLAM frame):
    SLAM occupied -> occupied      (the sensors saw something the plan does not show)
    SLAM free     -> free          (e.g. a door the plan draws closed, a removed wall)
    SLAM unknown  -> plan prior    (not seen yet: trust the plan)
"""
import glob
import math
import os
import re

import numpy as np
from scipy import ndimage

from .grid import FREE, OCC, UNKNOWN, Grid


def _rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def warp(grid, T, out_origin, out_shape, out_res=None):
    """Resample `grid` moved by T onto a target lattice (nearest neighbour)."""
    out_res = out_res or grid.res
    x, y, yaw = T
    ny, nx = out_shape
    qx = out_origin[0] + (np.arange(nx) + 0.5) * out_res
    qy = out_origin[1] + (np.arange(ny) + 0.5) * out_res
    QX, QY = np.meshgrid(qx, qy)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = QX - x, QY - y
    px, py = c * dx + s * dy, -s * dx + c * dy          # R^T (q - t)
    col = (px - grid.origin[0]) / grid.res - 0.5
    row = (py - grid.origin[1]) / grid.res - 0.5
    vals = ndimage.map_coordinates(grid.data.astype(np.int16), [row, col], order=0,
                                   mode='constant', cval=UNKNOWN)
    return Grid(vals.astype(np.int8), out_res, out_origin)


def transformed_extent(grid, T):
    x0, x1, y0, y1 = grid.extent
    corners = np.array([[x0, y0], [x1, y0], [x0, y1], [x1, y1]]).T
    p = _rot(T[2]) @ corners + np.array([[T[0]], [T[1]]])
    return p[0].min(), p[0].max(), p[1].min(), p[1].max()


def transform_grid(grid, x, y, yaw):
    """The same map content moved by (x, y, yaw), on a lattice that contains all of it."""
    ex = transformed_extent(grid, (x, y, yaw))
    res = grid.res
    origin = (math.floor(ex[0] / res) * res, math.floor(ex[2] / res) * res)
    shape = (int(math.ceil((ex[3] - origin[1]) / res)), int(math.ceil((ex[1] - origin[0]) / res)))
    return warp(grid, (x, y, yaw), origin, shape)


def fuse(prior, slam, T=(0.0, 0.0, 0.0)):
    """Fused map in the SLAM frame, on the SLAM lattice, extended to cover the prior."""
    res = slam.res
    px0, px1, py0, py1 = transformed_extent(prior, T)
    sx0, sx1, sy0, sy1 = slam.extent
    # extend the SLAM lattice by whole cells so SLAM cells copy across exactly
    kx0 = math.floor((min(px0, sx0) - sx0) / res)
    ky0 = math.floor((min(py0, sy0) - sy0) / res)
    kx1 = math.ceil((max(px1, sx1) - sx0) / res)
    ky1 = math.ceil((max(py1, sy1) - sy0) / res)
    origin = (slam.origin[0] + kx0 * res, slam.origin[1] + ky0 * res)
    shape = (ky1 - ky0, kx1 - kx0)
    out = warp(prior, T, origin, shape, res)
    ny, nx = slam.shape
    window = out.data[-ky0:-ky0 + ny, -kx0:-kx0 + nx]
    known = slam.data != UNKNOWN
    window[known] = slam.data[known]
    return out


def _occ_points(grid, max_points=4000, seed=0):
    r, c = np.nonzero(grid.occupied())
    if len(r) > max_points:
        idx = np.random.default_rng(seed).choice(len(r), max_points, replace=False)
        r, c = r[idx], c[idx]
    x, y = grid.cell_to_world(r, c)
    return np.vstack([x, y])


def estimate_alignment(prior, slam, init=(0.0, 0.0, 0.0), xy_range=0.6, yaw_range_deg=6.0,
                       trunc=0.3, inlier_dist=0.1):
    """Find T (prior -> SLAM frame) that best overlays SLAM walls on plan walls.

    Score = mean truncated distance from each SLAM-occupied cell (mapped into the prior
    frame) to the nearest plan wall. Truncation at `trunc` metres makes furniture and
    other things the plan does not show count as outliers instead of pulling the fit.
    Coarse-to-fine grid search around `init`.
    """
    pts = _occ_points(slam)
    if pts.shape[1] < 20:
        return {'x': init[0], 'y': init[1], 'yaw': init[2], 'score': math.inf, 'inliers': 0.0,
                'n_points': int(pts.shape[1])}
    dt = ndimage.distance_transform_edt(~prior.occupied()) * prior.res
    dt = np.minimum(dt, trunc)

    def score(qx, qy):
        col = np.floor((qx - prior.origin[0]) / prior.res).astype(int)
        row = np.floor((qy - prior.origin[1]) / prior.res).astype(int)
        ok = (row >= 0) & (row < dt.shape[0]) & (col >= 0) & (col < dt.shape[1])
        d = np.full(qx.shape, trunc)
        d[ok] = dt[row[ok], col[ok]]
        return d

    best = (math.inf, init)
    stages = [(xy_range, 0.1, yaw_range_deg, 1.0), (0.1, 0.02, 1.0, 0.2)]
    cx, cy, cyaw = init
    for rng, step, yrng, ystep in stages:
        offs = np.arange(-rng, rng + 1e-9, step)
        yaws = cyaw + np.radians(np.arange(-yrng, yrng + 1e-9, ystep))
        for yaw in yaws:
            R = _rot(yaw)
            q = R.T @ pts                                       # R^T p
            for tx in cx + offs:
                for ty in cy + offs:
                    u = R.T @ np.array([tx, ty])                # R^T t
                    s = score(q[0] - u[0], q[1] - u[1]).mean()
                    if s < best[0]:
                        best = (s, (tx, ty, yaw))
        cx, cy, cyaw = best[1]
    x, y, yaw = best[1]
    R = _rot(yaw)
    q = R.T @ (pts - np.array([[x], [y]]))
    d = score(q[0], q[1])
    return {'x': float(x), 'y': float(y), 'yaw': float(yaw), 'score': float(best[0]),
            'inliers': float((d <= inlier_dist).mean()), 'n_points': int(pts.shape[1])}


def save_version(grid, directory, name, comment=None):
    """Save as <directory>/<name>_v<N>.yaml with N one higher than the last saved version."""
    os.makedirs(directory, exist_ok=True)
    vs = [int(m.group(1)) for p in glob.glob(os.path.join(directory, f'{name}_v*.yaml'))
          if (m := re.search(r'_v(\d+)\.yaml$', p))]
    n = max(vs, default=0) + 1
    path = os.path.join(directory, f'{name}_v{n}.yaml')
    grid.save(path, comment)
    return path, n


def latest_version(directory, name):
    vs = [(int(m.group(1)), p) for p in glob.glob(os.path.join(directory, f'{name}_v*.yaml'))
          if (m := re.search(r'_v(\d+)\.yaml$', p))]
    return max(vs)[1] if vs else None


__all__ = ['fuse', 'warp', 'transform_grid', 'estimate_alignment', 'save_version', 'latest_version',
           'FREE', 'OCC']
