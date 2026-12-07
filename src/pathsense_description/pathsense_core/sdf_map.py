"""Turn a Gazebo SDF world into occupancy grids.

Two maps come out of one world:

* the PLAN PRIOR: only the structure a floor plan shows (walls, pillars, outline, lifts,
  stairs, amphitheatre). This is what the robot is given before its first run.
* the GROUND TRUTH: everything with a collision shape, including the test obstacles
  ("obstacle_*") and any injected mismatch objects. Used only for evaluation.

Only static boxes and cylinders are handled, which is all the PathSense worlds use.
"""
import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .grid import FREE, OCC, UNKNOWN, Grid

# Collision names / model names that are NOT part of the architectural plan.
NON_PLAN_PATTERNS = (r'^obstacle', r'^mismatch', r'^clutter', r'^block')


@dataclass
class Shape:
    name: str
    model: str
    kind: str            # 'box' | 'cylinder'
    x: float
    y: float
    yaw: float
    sx: float            # box size x / cylinder diameter
    sy: float
    zmin: float
    zmax: float

    @property
    def in_plan(self):
        return not any(re.match(p, self.name) or re.match(p, self.model) for p in NON_PLAN_PATTERNS)


def _pose(el):
    if el is None:
        return np.zeros(6)
    p = el.find('pose')
    if p is None or not (p.text or '').strip():
        return np.zeros(6)
    v = [float(t) for t in p.text.split()]
    return np.array((v + [0.0] * 6)[:6])


def _compose(a, b):
    """2.5D pose composition (yaw only; roll/pitch must be ~0 for map purposes)."""
    x, y, z, _, _, yaw = a
    bx, by, bz, br, bp, byaw = b
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * bx - s * by, y + s * bx + c * by, z + bz, br, bp, yaw + byaw])


def parse_sdf(path):
    """Return a list of Shape for every box/cylinder collision in the world."""
    root = ET.parse(path).getroot()
    world = root.find('world') if root.tag != 'world' else root
    shapes = []
    for model in world.iter('model'):
        mp = _pose(model)
        mname = model.get('name', '')
        for link in model.findall('link'):
            lp = _compose(mp, _pose(link))
            for col in link.findall('collision'):
                cp = _compose(lp, _pose(col))
                geo = col.find('geometry')
                if geo is None:
                    continue
                box, cyl = geo.find('box'), geo.find('cylinder')
                if box is not None:
                    sx, sy, sz = (float(t) for t in box.find('size').text.split())
                    shapes.append(Shape(col.get('name', ''), mname, 'box', cp[0], cp[1], cp[5],
                                        sx, sy, cp[2] - sz / 2, cp[2] + sz / 2))
                elif cyl is not None:
                    r = float(cyl.find('radius').text)
                    h = float(cyl.find('length').text)
                    shapes.append(Shape(col.get('name', ''), mname, 'cylinder', cp[0], cp[1], 0.0,
                                        2 * r, 2 * r, cp[2] - h / 2, cp[2] + h / 2))
    return shapes


def shapes_bounds(shapes):
    xs, ys = [], []
    for s in shapes:
        r = 0.5 * math.hypot(s.sx, s.sy)
        xs += [s.x - r, s.x + r]
        ys += [s.y - r, s.y + r]
    return min(xs), max(xs), min(ys), max(ys)


def rasterize(shapes, resolution=0.05, bounds=None, margin=2.0, zmin=0.05, zmax=1.5,
              grow=0.0):
    """Occupancy grid (FREE / OCC) of the shapes that cut the height slice [zmin, zmax].

    A cell is occupied when its centre lies inside a shape grown by `grow` metres plus
    half a cell, so 15 cm walls never get gaps at 5 cm resolution.
    """
    if bounds is None:
        bounds = shapes_bounds(shapes)
    x0, x1, y0, y1 = bounds
    x0, y0 = math.floor((x0 - margin) / resolution) * resolution, math.floor((y0 - margin) / resolution) * resolution
    nx = int(math.ceil((x1 + margin - x0) / resolution))
    ny = int(math.ceil((y1 + margin - y0) / resolution))
    occ = np.zeros((ny, nx), dtype=bool)
    pad = grow + 0.5 * resolution
    for s in shapes:
        if s.zmax < zmin or s.zmin > zmax:
            continue
        hx, hy = s.sx / 2 + pad, s.sy / 2 + pad
        rad = math.hypot(hx, hy)
        c0 = max(int((s.x - rad - x0) / resolution), 0)
        c1 = min(int((s.x + rad - x0) / resolution) + 1, nx)
        r0 = max(int((s.y - rad - y0) / resolution), 0)
        r1 = min(int((s.y + rad - y0) / resolution) + 1, ny)
        if c0 >= c1 or r0 >= r1:
            continue
        cx = x0 + (np.arange(c0, c1) + 0.5) * resolution - s.x
        cy = y0 + (np.arange(r0, r1) + 0.5) * resolution - s.y
        X, Y = np.meshgrid(cx, cy)
        if s.kind == 'cylinder':
            m = X * X + Y * Y <= hx * hx
        else:
            c, sn = math.cos(s.yaw), math.sin(s.yaw)
            u, v = c * X + sn * Y, -sn * X + c * Y
            m = (np.abs(u) <= hx) & (np.abs(v) <= hy)
        occ[r0:r1, c0:c1] |= m
    data = np.where(occ, OCC, FREE).astype(np.int8)
    return Grid(data, resolution, (x0, y0))


def disk(radius_cells):
    k = int(round(radius_cells))
    yy, xx = np.ogrid[-k:k + 1, -k:k + 1]
    return xx * xx + yy * yy <= k * k


def building_interior(grid, seed_xy=(0.0, 0.0), r_start=1.5, r_step=0.5, r_max=6.0, tol=0.02):
    """Boolean mask of the inside of the building outline.

    Door and entrance gaps in the outer wall are closed with a morphological closing of
    growing radius, then the holes are filled. The radius grows until the interior area
    changes by less than `tol` (relative), so floors with wide entrances still close.
    """
    r, c = grid.world_to_cell(*seed_xy)
    pad = int(math.ceil(r_max / grid.res)) + 2
    occ = np.pad(grid.occupied(), pad)
    dist_to_occ = ndimage.distance_transform_edt(~occ) * grid.res
    prev = None
    rad = r_start
    while rad <= r_max + 1e-9:
        # closing = erosion(dilation), both with a disk of radius `rad`, via distance transforms
        dilated = dist_to_occ <= rad
        closed = ndimage.distance_transform_edt(dilated) * grid.res > rad
        interior = ndimage.binary_fill_holes(closed)[pad:-pad, pad:-pad]
        area = interior.sum()
        if prev is not None and interior[r, c] and abs(area - prev) <= tol * prev:
            return interior
        prev = area
        rad += r_step
    return interior


def mark_unreachable_unknown(grid, seed_xy=(0.0, 0.0)):
    """Free cells outside the building outline, or not 4-connected to the seed (the
    lobby), become UNKNOWN. No floor plan describes the outside of the building.
    """
    r, c = grid.world_to_cell(*seed_xy)
    if not grid.inside(r, c) or not grid.free()[r, c]:
        raise ValueError(f'seed {seed_xy} is not in free space')
    out = grid.copy()
    out.data[grid.free() & ~building_interior(grid, seed_xy)] = UNKNOWN
    lab, _ = ndimage.label(out.free())
    out.data[out.free() & (lab != lab[r, c])] = UNKNOWN
    return out


def world_to_maps(sdf_path, resolution=0.05, seed_xy=(0.0, 0.0), zmin=0.05, zmax=1.5):
    """Return (prior, ground_truth) grids on the same raster for one SDF world."""
    shapes = parse_sdf(sdf_path)
    bounds = shapes_bounds([s for s in shapes if s.in_plan])
    gt = rasterize(shapes, resolution, bounds, zmin=zmin, zmax=zmax)
    prior = rasterize([s for s in shapes if s.in_plan], resolution, bounds, zmin=zmin, zmax=zmax)
    prior = mark_unreachable_unknown(prior, seed_xy)
    # the ground truth keeps the same "outside" region as the plan
    gt.data[prior.unknown()] = UNKNOWN
    return prior, gt


def stair_landings(sdf_path):
    """Stair id -> dict(landing=(x, y), first_step=(x, y), approach=(x, y), heading=yaw).

    The approach pose is 0.8 m in front of the first step, facing up the stairs. This is
    where the navigator hands over to stair mode.
    """
    shapes = parse_sdf(sdf_path)
    landings = {m.group(1): s for s in shapes if (m := re.match(r'landing_(.+?)_c$', s.name))}
    steps = {}
    for s in shapes:
        m = re.match(r'step_(.+?)_(\d+)_c$', s.name)
        if m:
            steps.setdefault(m.group(1), []).append((int(m.group(2)), s))
    out = {}
    for sid, land in landings.items():
        key = sid.replace(' ', '')
        if sid in steps:
            first = min(steps[sid], key=lambda t: t[0])[1]
            dx, dy = land.x - first.x, land.y - first.y
        else:
            first, dx, dy = land, 1.0, 0.0
        n = math.hypot(dx, dy) or 1.0
        dx, dy = dx / n, dy / n
        # distance from the first step centre to its front edge, along the climb direction
        half = 0.5 * (abs(dx) * first.sx + abs(dy) * first.sy) if first is not land else 0.5 * land.sx
        ax, ay = first.x - dx * (half + 0.8), first.y - dy * (half + 0.8)
        out[key] = {'landing': (land.x, land.y), 'first_step': (first.x, first.y),
                    'approach': (ax, ay), 'heading': math.atan2(dy, dx)}
    return out
