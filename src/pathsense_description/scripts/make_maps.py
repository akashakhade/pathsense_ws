#!/usr/bin/env python3
"""Generate the plan-prior and ground-truth maps of every floor from its Gazebo world.

    python3 scripts/make_maps.py                       # all floors in config/floors.yaml
    python3 scripts/make_maps.py --world my.sdf --name test --out /tmp/maps

prior : walls, pillars, outline, lifts, stairs = what the floor plan shows
gt    : the prior plus every other collision object (test obstacles, injected clutter)
Both use the world frame (= SLAM `map` frame, since the robot spawns at the lobby 0 0 0),
5 cm cells, and mark the outside of the building as unknown.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from pathsense_core.floors import load_floors  # noqa: E402
from pathsense_core.sdf_map import world_to_maps  # noqa: E402


def make(world, prior_path, gt_path, res=0.05):
    prior, gt = world_to_maps(world, res)
    os.makedirs(os.path.dirname(os.path.abspath(prior_path)), exist_ok=True)
    src = os.path.basename(world)
    prior.save(prior_path, f'PLAN PRIOR generated from {src} by make_maps.py\n'
                           'walls / pillars / outline / lifts / stairs only (what a floor plan shows)')
    gt.save(gt_path, f'GROUND TRUTH generated from {src} by make_maps.py\n'
                     'every collision object, incl. obstacles the plan does not show (evaluation only)')
    extra = int((gt.occupied() & ~prior.occupied()).sum())
    print(f'{src}: {prior.shape[1]}x{prior.shape[0]} cells, '
          f'{extra} ground-truth obstacle cells not in the plan -> {prior_path}, {gt_path}')
    return prior, gt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', help='single world instead of all floors')
    ap.add_argument('--name', help='output name for --world')
    ap.add_argument('--out', help='output directory for --world')
    ap.add_argument('--res', type=float, default=0.05)
    a = ap.parse_args()
    if a.world:
        name = a.name or os.path.splitext(os.path.basename(a.world))[0]
        out = a.out or '.'
        make(a.world, os.path.join(out, f'{name}_prior.yaml'), os.path.join(out, f'{name}_gt.yaml'), a.res)
        return
    for fl in load_floors()['floors']:
        make(fl['world'], fl['prior_map'], fl['gt_map'], a.res)


if __name__ == '__main__':
    main()
