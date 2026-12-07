"""8-connected A* on an occupancy grid: the baseline for comparing planning effort.

This mirrors what a grid planner (e.g. Nav2 NavFn with use_astar) has to search when it
has no topological graph: every cell of the map is a node.
"""
import heapq
import math

import numpy as np
from scipy import ndimage

SQ2 = math.sqrt(2.0)
MOVES = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
         (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]


def passable_mask(grid, robot_radius=0.30):
    return ndimage.distance_transform_edt(grid.free()) * grid.res >= robot_radius


def nearest_passable(mask, r, c, max_r=40):
    if mask[r, c]:
        return r, c
    for k in range(1, max_r):
        win = mask[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1]
        rr, cc = np.nonzero(win)
        if len(rr):
            i = int(np.argmin((rr - min(k, r)) ** 2 + (cc - min(k, c)) ** 2))
            return int(rr[i] + max(r - k, 0)), int(cc[i] + max(c - k, 0))
    return None


def astar_grid(mask, start, goal, res=0.05):
    """Return (path_cells or None, length_m, expanded_nodes)."""
    ny, nx = mask.shape
    gr, gc = goal
    sr, sc = start

    def h(r, c):
        dr, dc = abs(r - gr), abs(c - gc)
        return (max(dr, dc) + (SQ2 - 1.0) * min(dr, dc))

    g = {start: 0.0}
    prev = {}
    closed = np.zeros(mask.shape, dtype=bool)
    pq = [(h(sr, sc), 0.0, sr, sc)]
    expanded = 0
    while pq:
        _, d, r, c = heapq.heappop(pq)
        if closed[r, c]:
            continue
        closed[r, c] = True
        expanded += 1
        if (r, c) == goal:
            path = [goal]
            while path[-1] != start:
                path.append(prev[path[-1]])
            return path[::-1], d * res, expanded
        for dr, dc, w in MOVES:
            rr, cc = r + dr, c + dc
            if 0 <= rr < ny and 0 <= cc < nx and mask[rr, cc] and not closed[rr, cc]:
                if dr and dc and not (mask[r + dr, c] and mask[r, c + dc]):
                    continue          # no corner cutting
                nd = d + w
                if nd < g.get((rr, cc), math.inf):
                    g[(rr, cc)] = nd
                    prev[(rr, cc)] = (r, c)
                    heapq.heappush(pq, (nd + h(rr, cc), nd, rr, cc))
    return None, math.inf, expanded
