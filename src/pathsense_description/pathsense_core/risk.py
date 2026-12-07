"""Risk field over an occupancy grid (the R(n) term of the concept paper, made precise).

For every free cell p:

    D_obs(p)     = 1 / (d(p) + eps)            d = distance to the nearest obstacle [m]
    W_narrow(p)  = 1 / w(p)                    w = local passage width = 2 * max d within r_w
    C_density(p) = occupied fraction of the disc of radius r_c around p

    R(p) = alpha * D_obs + beta * W_narrow + gamma * C_density

Risk is integrated along an edge, so it becomes part of the path cost g(n):

    cost(e) = integral over e of (1 + lambda * R(p)) ds   >=   length(e)

Because cost >= length >= straight-line distance, the Euclidean heuristic stays
admissible and A* / Dijkstra remain optimal for the risk-weighted cost.
Unknown cells count as obstacles (a plan says nothing about them).
"""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass
class RiskParams:
    alpha: float = 1.0      # obstacle proximity weight
    beta: float = 1.0       # narrow passage weight
    gamma: float = 2.0      # obstacle density weight
    eps: float = 0.1        # [m] keeps D_obs finite
    width_radius: float = 0.6     # [m] window for the local passage width
    density_radius: float = 1.0   # [m] window for the obstacle density
    max_risk: float = 20.0        # clip inside walls / unknown


class RiskField:
    def __init__(self, grid, params=None):
        self.grid = grid
        self.p = params or RiskParams()
        res = grid.res
        blocked = ~grid.free()
        self.clearance = ndimage.distance_transform_edt(~blocked) * res
        k = max(1, int(round(self.p.width_radius / res)))
        width = 2.0 * ndimage.maximum_filter(self.clearance, size=2 * k + 1)
        kc = max(1, int(round(self.p.density_radius / res)))
        yy, xx = np.ogrid[-kc:kc + 1, -kc:kc + 1]
        disc = (xx * xx + yy * yy <= kc * kc).astype(np.float64)
        density = ndimage.convolve(blocked.astype(np.float64), disc / disc.sum(), mode='constant', cval=1.0)
        self.d_obs = 1.0 / (self.clearance + self.p.eps)
        self.w_narrow = 1.0 / np.maximum(width, res)
        self.c_density = density
        r = self.p.alpha * self.d_obs + self.p.beta * self.w_narrow + self.p.gamma * self.c_density
        r[blocked] = self.p.max_risk
        self.risk = np.minimum(r, self.p.max_risk)

    def _sample(self, arr, xs, ys, outside):
        r, c = self.grid.world_to_cell(xs, ys)
        ok = self.grid.inside(r, c)
        out = np.full(np.shape(xs), outside, dtype=np.float64)
        out[ok] = arr[r[ok], c[ok]]
        return out

    def risk_at(self, xs, ys):
        return self._sample(self.risk, np.asarray(xs, float), np.asarray(ys, float), self.p.max_risk)

    def clearance_at(self, xs, ys):
        return self._sample(self.clearance, np.asarray(xs, float), np.asarray(ys, float), 0.0)

    def integrate(self, polyline, lam, step=0.1):
        """Return dict(length, cost, mean_risk, min_clearance) along a polyline [(x, y), ...]."""
        pts = densify(polyline, step)
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        length = float(seg.sum())
        if length == 0.0:
            return {'length': 0.0, 'cost': 0.0, 'mean_risk': 0.0,
                    'min_clearance': float(self.clearance_at(pts[:1, 0], pts[:1, 1])[0])}
        mid = 0.5 * (pts[1:] + pts[:-1])
        rk = self.risk_at(mid[:, 0], mid[:, 1])
        cl = self.clearance_at(pts[:, 0], pts[:, 1])
        return {'length': length,
                'cost': float(np.sum(seg * (1.0 + lam * rk))),
                'mean_risk': float(np.sum(seg * rk) / length),
                'min_clearance': float(cl.min())}


def densify(polyline, step=0.1):
    pts = np.asarray(polyline, dtype=np.float64).reshape(-1, 2)
    if len(pts) < 2:
        return pts
    out = [pts[:1]]
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.hypot(*(b - a)) / step)))
        t = np.arange(1, n + 1)[:, None] / n
        out.append(a + t * (b - a))
    return np.vstack(out)


def line_of_sight(grid, clearance, a, b, min_clearance=0.25, step=None):
    """True if the straight segment a-b stays in free space with at least `min_clearance`."""
    step = step or grid.res
    pts = densify([a, b], step)
    r, c = grid.world_to_cell(pts[:, 0], pts[:, 1])
    if not np.all(grid.inside(r, c)):
        return False
    return bool(np.all(clearance[r, c] >= min_clearance))
