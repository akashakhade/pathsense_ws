# Floor-plan navigation experiments

This is the evaluation code for the paper *"Plan-to-Path: floor-plan-prior navigation with
risk-aware topological routing in a multi-floor campus"*. It tests one claim: **a robot
that is given the building's floor plan can do its first task without a mapping run, and
gets better as its own SLAM map corrects the plan.**

There are two layers:

| layer | needs | what it measures | time |
|---|---|---|---|
| offline (`offline_planning_eval.py`) | Python only (numpy, scipy, scikit-image) | route quality, planning effort, blocked corridors, multi-floor routing | ~2 min |
| closed loop (`run_experiments.sh`) | ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox | success, time, path, clearance, map quality with the real stack | hours |

## What was added

```
pathsense_core/            ROS-free library (unit tested: python3 -m pytest test/)
  grid.py                  occupancy grid + Nav2 PGM/YAML I/O
  sdf_map.py               Gazebo world -> plan prior + ground-truth maps, stair handover poses
  risk.py                  risk field R(p) = a/(d+eps) + b/width + c*density, edge integration
  skeleton.py              floor plan -> topological graph (skeleton, junctions, room/stair attach)
  graph.py                 route graph, A* / Dijkstra, risk-weighted cost, tours, waypoints
  multifloor.py            building graph: floors joined by stair edges
  fusion.py                plan <-> SLAM alignment (truncated chamfer search) and fusion
  metrics.py               map scores and trajectory metrics against ground truth
  gridplan.py              8-connected grid A* (planning-effort baseline)
scripts/
  make_maps.py             maps/<floor>_prior.yaml and maps/<floor>_gt.yaml
  build_graphs.py          config/auto/<floor>_graph.yaml + building.yaml (+ --png figures)
  make_variants.py         plan-mismatch worlds: clutter, blocked corridor
  offline_planning_eval.py experiments E1-E5 -> results/offline/
  map_fusion_node.py       ROS node: /map (SLAM) + prior -> /fused_map, saves map versions
  graph_navigator.py       (updated) risk-aware routing, curved-edge waypoints, graph replanning
  benchmark_runner.py      ROS node: drives a seeded room sequence, logs every leg
  run_experiments.sh       full closed-loop matrix (headless Gazebo)
  analyze_results.py       tables (Markdown + LaTeX) and figures
launch/nav_experiment.launch.py   mode:=slam | prior | hybrid
```

### How the paper's method maps to the code

| paper | code |
|---|---|
| floor plan -> metric map (Alg. 1) | `sdf_map.world_to_maps` (from the simulated building; a plan-image detector would replace this step on real plans) |
| skeleton -> topological graph (Alg. 2) | `skeleton.skeleton_graph` + `attach_point` |
| risk term R(n) | `risk.RiskField`. It is **integrated along edges into g(n)**, so `cost >= length` and the Euclidean heuristic stays admissible (the concept paper's `f = g + h + R` was not) |
| multi-floor graph G_total = U G_i U E_stair (Alg. 4, 5) | `multifloor.Building`. Each floor has its own graph and map, which matches the real campus: the three floors are different, so G_i = T(G_1) does not hold |
| hybrid SLAM execution (Alg. 6) | `nav_experiment.launch.py mode:=hybrid` + `map_fusion_node.py` + Nav2 |

Room label positions come from the room nodes of the hand-drawn graphs (on a real plan they
would come from room detection / OCR). Stair handover poses come from the stair geometry in
the worlds.

## 1. Offline experiments (no ROS)

```bash
cd ~/pathsense_ws/src/pathsense_description
pip install numpy scipy scikit-image matplotlib pyyaml pytest   # or the python3-* apt packages
python3 -m pytest test/ -q
python3 scripts/make_maps.py            # only if a world changed
python3 scripts/build_graphs.py --png docs
python3 scripts/offline_planning_eval.py
```

Results go to `results/offline/` (`summary.md`, CSV per experiment, figures). The committed
results come from this exact command.

## 2. Closed-loop experiments (Gazebo)

```bash
sudo apt install ros-jazzy-nav2-amcl ros-jazzy-nav2-map-server python3-scipy python3-skimage
cd ~/pathsense_ws && colcon build --symlink-install && source install/setup.bash

# try one episode by hand first (3 terminals)
ros2 launch pathsense_description gazebo.launch.py rviz:=false use_tof:=false \
  world:=$(ros2 pkg prefix pathsense_description)/share/pathsense_description/worlds/college_ground_floor.sdf
ros2 launch pathsense_description nav_experiment.launch.py mode:=prior \
  prior_map:=$(ros2 pkg prefix pathsense_description)/share/pathsense_description/maps/ground_prior.yaml
ros2 run pathsense_description graph_navigator.py --localizer amcl \
  --graph $(ros2 pkg prefix pathsense_description)/share/pathsense_description/config/auto/ground_graph.yaml

# then the matrix (start small)
FLOORS=ground WORLDS="original clutter" SEEDS=1 LEGS=4 \
  ros2 run pathsense_description run_experiments.sh
ros2 run pathsense_description analyze_results.py ~/pathsense_experiments/runs
```

Defaults: 3 floors x 3 worlds x 3 seeds x 6 conditions x 6 legs = 972 legs. At roughly 1 min
per leg plus about 40 s startup per episode, that is about 20 h; run it overnight, or set
`FLOORS`, `WORLDS`, `SEEDS`, `CONDITIONS` and `LEGS` to run it in parts. Finished episodes are
skipped when the script is run again (`SKIP_DONE=1`).

### Conditions

| condition | map at start | localisation | routing |
|---|---|---|---|
| `slam_direct` | none | SLAM | none: NavigateToPose to the room |
| `slam_graph` | none | SLAM | hand-drawn graph (original PathSense) |
| `prior_graph` | floor plan | AMCL on the plan | generated graph, risk lambda = 0.5 |
| `hybrid_graph` | floor plan, fused with SLAM while driving | SLAM | generated graph |
| `hybrid_graph_run2` | fused map saved by run 1 | SLAM | generated graph, risk from the fused map |
| `oracle` | ground truth | AMCL | generated graph (upper bound) |

### Worlds

`original` (as built, with the existing test obstacles), `clutter` (12 random boxes that are
not on the plan, every room still reachable), `blocked` (a busy corridor that the plan shows
open is closed; an alternative route exists).

### Metrics (per leg, ground truth from Gazebo's exact `/odom`)

success, time, path length, time to first motion, minimum and mean clearance to real
obstacles, time closer than 0.3 m, contact (clearance < 0.25 m), Nav2 recoveries, graph
replans; per episode: map IoU, wall precision and recall, coverage and false-free rate of
the final map against the ground truth; for hybrid runs, the plan-to-SLAM alignment error
(`/fusion/status`, truth = identity in simulation).

## Limits to state in the paper

- The plan prior comes from the simulated building, so it is geometrically exact. Real plans
  have scale and drawing errors; `fusion.estimate_alignment` and the `align` parameter of
  `map_fusion_node` are the hook for that, and a test with perturbed priors (scale, shift,
  missing doors) is the next experiment.
- Room labels are taken from the hand graphs, not detected in an image.
- Stair climbing is not simulated across floors (each floor is its own world). Multi-floor
  results are route-level; the stair handover poses are real and reachable on every floor.
- Offline results are route-level. Nav2 still plans on the grid between graph waypoints.
