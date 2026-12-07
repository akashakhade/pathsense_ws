#!/usr/bin/env bash
# Closed-loop Gazebo experiments for the floor-plan navigation paper.
#
#   source install/setup.bash
#   ros2 run pathsense_description run_experiments.sh                 # full default matrix
#   FLOORS="ground" WORLDS="clutter" SEEDS="1" CONDITIONS="prior_graph hybrid_graph" \
#     ros2 run pathsense_description run_experiments.sh               # a small subset
#   ros2 run pathsense_description analyze_results.py ~/pathsense_experiments/runs
#
# Every episode = fresh Gazebo (headless) + navigation stack + benchmark_runner.py driving
# the same LEGS random rooms (chosen by the seed) from the lobby.
#
# Conditions
#   slam_direct        SLAM from scratch, no graph: NavigateToPose straight to each room
#   slam_graph         SLAM from scratch + hand-drawn graph (the original PathSense system)
#   prior_graph        plan prior + AMCL + generated graph (first task without exploration)
#   hybrid_graph       plan prior fused with live SLAM + generated graph (saves fused map v1)
#   hybrid_graph_run2  second run in the same world, starting from the fused map of run 1
#   oracle             perfect map (ground truth) + AMCL + generated graph (upper bound)
#
# Worlds: original (as built), clutter (12 boxes not in the plan), blocked (a corridor the
# plan shows open is closed). Variants are generated with make_variants.py.
set -u

FLOORS=${FLOORS:-"ground first lower_ground"}
WORLDS=${WORLDS:-"original clutter blocked"}
SEEDS=${SEEDS:-"1 2 3"}
CONDITIONS=${CONDITIONS:-"slam_direct slam_graph prior_graph hybrid_graph hybrid_graph_run2 oracle"}
LEGS=${LEGS:-6}
RISK_LAMBDA=${RISK_LAMBDA:-0.5}
OUT=${OUT:-$HOME/pathsense_experiments/runs}
WORLD_DIR=${WORLD_DIR:-$HOME/pathsense_experiments/worlds}
LEG_TIMEOUT=${LEG_TIMEOUT:-300}           # sim seconds per leg
EPISODE_TIMEOUT=${EPISODE_TIMEOUT:-2400}  # wall seconds per episode
GZ_FLAGS=${GZ_FLAGS:-"-s --headless-rendering"}
STARTUP_WAIT=${STARTUP_WAIT:-20}
SKIP_DONE=${SKIP_DONE:-1}                 # skip episodes that already have legs.csv

SHARE=$(ros2 pkg prefix pathsense_description)/share/pathsense_description
LIB=$(ros2 pkg prefix pathsense_description)/lib/pathsense_description
mkdir -p "$OUT" "$WORLD_DIR"
PGIDS=()

cleanup() {
  for pg in "${PGIDS[@]}"; do kill -INT -- "-$pg" 2>/dev/null; done
  sleep 6                                   # map_fusion saves its map on SIGINT
  for pg in "${PGIDS[@]}"; do kill -KILL -- "-$pg" 2>/dev/null; done
  pkill -KILL -f "gz sim" 2>/dev/null
  pkill -KILL -f "ruby.*gz" 2>/dev/null
  PGIDS=()
  sleep 2
}
trap 'cleanup; exit 130' INT TERM

start_bg() {   # start_bg <logfile> <cmd...>   -> own process group
  local log=$1; shift
  setsid "$@" >"$log" 2>&1 &
  PGIDS+=($!)
}

world_files() {   # sets WORLD_SDF and GT_MAP for floor $1, world kind $2, seed $3
  local floor=$1 kind=$2 seed=$3
  if [ "$kind" = original ]; then
    WORLD_SDF=$(python3 - "$SHARE" "$floor" <<'EOF'
import sys, yaml, os
cfg = yaml.safe_load(open(os.path.join(sys.argv[1], 'config', 'floors.yaml')))
print(os.path.join(sys.argv[1], next(f['world'] for f in cfg['floors'] if f['name'] == sys.argv[2])))
EOF
)
    GT_MAP=$SHARE/maps/${floor}_gt.yaml
  else
    local name=${floor}_${kind}_s${seed}
    if [ ! -f "$WORLD_DIR/$name.sdf" ]; then
      python3 "$LIB/make_variants.py" --floor "$floor" --kind "$kind" --seed "$seed" --out "$WORLD_DIR" || return 1
    fi
    WORLD_SDF=$WORLD_DIR/$name.sdf
    GT_MAP=$WORLD_DIR/${name}_gt.yaml
  fi
}

run_episode() {   # floor world seed condition
  local floor=$1 world=$2 seed=$3 cond=$4
  local dir=$OUT/$floor/${world}_s$seed/$cond
  if [ "$SKIP_DONE" = 1 ] && [ -f "$dir/legs.csv" ]; then echo "skip $dir"; return 0; fi
  world_files "$floor" "$world" "$seed" || { echo "no world for $floor/$world/$seed"; return 1; }
  local prior=$SHARE/maps/${floor}_prior.yaml
  local graph=$SHARE/config/auto/${floor}_graph.yaml
  local mode planner=graph localizer=slam map_topic=/map lam=$RISK_LAMBDA risk_map=$prior run=1
  case $cond in
    slam_direct)  mode=slam;   planner=direct; lam=0 ;;
    slam_graph)   mode=slam;   graph=$(python3 -c "import yaml;c=yaml.safe_load(open('$SHARE/config/floors.yaml'));print('$SHARE/'+[f['hand_graph'] for f in c['floors'] if f['name']=='$floor'][0])"); lam=0 ;;
    prior_graph)  mode=prior;  localizer=amcl ;;
    hybrid_graph) mode=hybrid; map_topic=/fused_map ;;
    hybrid_graph_run2)
      mode=hybrid; map_topic=/fused_map; run=2
      prior=$(ls -1 "$OUT/$floor/${world}_s$seed/hybrid_graph/maps"/fused_v*.yaml 2>/dev/null | sort -V | tail -1)
      [ -z "$prior" ] && { echo "run2 needs hybrid_graph first ($floor/$world/$seed)"; return 1; }
      risk_map=$prior ;;
    oracle)       mode=prior;  localizer=amcl; prior=$GT_MAP; risk_map=$GT_MAP ;;
    *) echo "unknown condition $cond"; return 1 ;;
  esac
  mkdir -p "$dir/maps"
  echo "=== $floor / $world seed $seed / $cond  (mode=$mode planner=$planner lambda=$lam)"
  start_bg "$dir/gazebo.log" ros2 launch pathsense_description gazebo.launch.py rviz:=false use_tof:=false \
      world:="$WORLD_SDF" gz_flags:="$GZ_FLAGS"
  sleep "$STARTUP_WAIT"
  start_bg "$dir/nav.log" ros2 launch pathsense_description nav_experiment.launch.py mode:=$mode \
      prior_map:="$prior" rviz:=false save_dir:="$dir/maps" map_name:=fused
  sleep 5
  timeout --signal=INT "$EPISODE_TIMEOUT" ros2 run pathsense_description benchmark_runner.py \
      --condition "$cond" --planner $planner --graph "$graph" --localizer $localizer \
      --risk-map "$risk_map" --risk-lambda "$lam" --gt-map "$GT_MAP" --map-topic "$map_topic" \
      --floor "$floor" --world "${world}_s$seed" --run $run --legs "$LEGS" --seed "$seed" \
      --leg-timeout "$LEG_TIMEOUT" --out "$dir" >"$dir/benchmark.log" 2>&1
  echo "    benchmark exit code $? -> $dir"
  cleanup
}

for floor in $FLOORS; do
  for world in $WORLDS; do
    for seed in $SEEDS; do
      for cond in $CONDITIONS; do
        run_episode "$floor" "$world" "$seed" "$cond"
      done
    done
  done
done
echo "All done. Analyse with: ros2 run pathsense_description analyze_results.py $OUT"
