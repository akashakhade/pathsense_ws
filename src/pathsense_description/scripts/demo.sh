#!/bin/bash
# PathSense demo: one command starts everything, in the right order, and stops it cleanly.
#
#   ros2 run pathsense_description demo.sh                 # ground floor, floor-plan navigation
#   ros2 run pathsense_description demo.sh first           # first floor
#   ros2 run pathsense_description demo.sh ground slam     # live SLAM instead of the floor plan
#   ros2 run pathsense_description demo.sh ground prior --gui       # also open the Gazebo window
#   ros2 run pathsense_description demo.sh ground prior --cameras   # simulate the two cameras
#   ros2 run pathsense_description demo.sh ground prior --no-rviz   # no RViz (slowest laptops)
#
# Floors: ground | first | lower_ground.  Modes: prior (default) | slam.
# Then type a room number at the prompt (e.g. 17), "tour", "lobby", "list" or "quit".
# Ctrl+C or "quit" stops the whole stack. Logs: ~/.pathsense/logs/
#
# Made for a slow laptop: the Gazebo window and the cameras are off unless asked for
# (RViz shows the robot, map, laser and route), and leftovers of an earlier run are
# stopped first, because a second Gazebo or stale ROS shared memory makes everything hang.

FLOOR=ground
MODE=prior
GUI=false
CAMERAS=false
RVIZ=true
POS=()
for a in "$@"; do
  case $a in
    --gui) GUI=true ;;
    --cameras) CAMERAS=true ;;
    --no-rviz) RVIZ=false ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    -*) echo "unknown option $a (use --gui, --cameras, --no-rviz)"; exit 1 ;;
    *) POS+=("$a") ;;
  esac
done
[ ${#POS[@]} -ge 1 ] && FLOOR=${POS[0]}
[ ${#POS[@]} -ge 2 ] && MODE=${POS[1]}

case $FLOOR in
  ground)       WORLD=college_ground_floor.sdf ;;
  first)        WORLD=college_first_floor.sdf ;;
  lower_ground) WORLD=college_lower_ground_floor.sdf ;;
  *) echo "floor must be ground, first or lower_ground (got '$FLOOR')"; exit 1 ;;
esac
case $MODE in
  prior) LOCALIZER=amcl; NAV_READY=2 ;;   # map_server+AMCL and Nav2: two lifecycle managers
  slam)  LOCALIZER=slam; NAV_READY=1 ;;
  *) echo "mode must be prior or slam (got '$MODE')"; exit 1 ;;
esac

# ---------------------------------------------------------------- environment
if [ -z "$ROS_DISTRO" ]; then
  source /opt/ros/jazzy/setup.bash
fi
if ! ros2 pkg prefix pathsense_description >/dev/null 2>&1; then
  WS=$(cd "$(dirname "$0")/../../../.." 2>/dev/null && pwd)
  for f in "$WS/install/setup.bash" "$HOME/pathsense_ws/install/setup.bash"; do
    [ -f "$f" ] && source "$f" && break
  done
fi
SHARE=$(ros2 pkg prefix pathsense_description 2>/dev/null)/share/pathsense_description
if [ ! -d "$SHARE" ]; then
  echo "pathsense_description not found. Build first:  cd ~/pathsense_ws && colcon build --symlink-install"
  exit 1
fi
LOG=$HOME/.pathsense/logs
mkdir -p "$LOG"

say() { echo -e "\033[1;36m[demo]\033[0m $*"; }
fail() { echo -e "\033[1;31m[demo] $*\033[0m"; }

# ---------------------------------------------------------------- cleanup
# Patterns match the executables only (not shells or editors that mention them).
PATTERNS=('^gz sim' '^ruby .*gz_tools_vendor' '^/bin/sh -c ruby .*gz sim'
          '^/opt/ros/jazzy/lib/(nav2_|ros_gz|robot_state_publisher|slam_toolbox|twist_mux|rviz2)'
          '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch pathsense_description'
          'pathsense_description/(graph_navigator|map_fusion_node|benchmark_runner)\.py')

stop_stack() {
  for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
  for _ in $(seq 20); do                       # give nodes up to 10 s to exit cleanly
    left=0
    for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && left=1; done
    [ $left = 0 ] && break
    sleep 0.5
  done
  for p in "${PATTERNS[@]}"; do pkill -9 -f "$p" 2>/dev/null; done
  # stale Fast DDS shared memory from killed nodes makes the next start hang
  if ! pgrep -f '^/opt/ros/jazzy/lib/' >/dev/null; then
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  fi
  ros2 daemon stop >/dev/null 2>&1
}

finish() {
  trap - EXIT INT TERM
  echo
  say "stopping everything ..."
  stop_stack
  say "done. Logs are in $LOG"
  exit 0
}

wait_for() {   # wait_for <seconds> <description> <command...>
  local t=$1 what=$2; shift 2
  for _ in $(seq "$t"); do
    "$@" >/dev/null 2>&1 && return 0
    sleep 1
  done
  fail "timed out waiting for $what"
  return 1
}

say "floor=$FLOOR  mode=$MODE  gazebo window=$GUI  cameras=$CAMERAS  rviz=$RVIZ"
say "stopping anything left over from an earlier run ..."
stop_stack
trap finish EXIT INT TERM

# ---------------------------------------------------------------- 1. Gazebo
GZ_FLAGS="-s --headless-rendering"
[ $GUI = true ] && GZ_FLAGS=""
say "1/3 starting Gazebo ($WORLD) ..."
ros2 launch pathsense_description gazebo.launch.py rviz:=false use_tof:=false use_cameras:=$CAMERAS \
  gz_flags:="$GZ_FLAGS" world:="$SHARE/worlds/$WORLD" > "$LOG/gazebo.log" 2>&1 &
if ! wait_for 120 "the robot to appear in Gazebo" grep -q "Entity creation successful" "$LOG/gazebo.log"; then
  tail -20 "$LOG/gazebo.log"; exit 1
fi
if grep -q "Found additional publishers" "$LOG/gazebo.log"; then
  fail "another Gazebo is still running. Close it (or reboot) and start the demo again."; exit 1
fi
wait_for 30 "the laser scan" timeout 5 ros2 topic echo /scan --once --field header.frame_id || exit 1
say "    Gazebo is running"

# ---------------------------------------------------------------- 2. Nav2 (+ RViz)
say "2/3 starting navigation ($MODE mode) and RViz ..."
ros2 launch pathsense_description nav_experiment.launch.py mode:=$MODE rviz:=$RVIZ \
  prior_map:="$SHARE/maps/${FLOOR}_prior.yaml" > "$LOG/nav.log" 2>&1 &
ready() { [ "$(grep -c 'Managed nodes are active' "$LOG/nav.log")" -ge $NAV_READY ]; }
if ! wait_for 120 "Nav2 to become active" ready; then
  grep -E "ERROR|FATAL" "$LOG/nav.log" | tail -10; exit 1
fi
say "    navigation is ready"

# ---------------------------------------------------------------- 3. navigator
say "3/3 starting the route-graph navigator"
say "    type a room number (e.g. 17), 'tour', 'lobby', 'list' or 'quit'"
echo
python3 "$(ros2 pkg prefix pathsense_description)/lib/pathsense_description/graph_navigator.py" \
  --localizer $LOCALIZER --graph "$SHARE/config/auto/${FLOOR}_graph.yaml"
