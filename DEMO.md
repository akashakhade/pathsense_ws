# PathSense demo guide (for the presentation)

One command starts Gazebo, navigation and RViz in the right order, checks that each part is
ready, and stops everything cleanly when you finish. It is set up for a slow laptop: the Gazebo
window and the cameras are off (RViz shows the robot, the map, the laser, the safety zones and the route).

## Before the presentation (once, with internet)

```bash
cd ~/pathsense_ws
git pull
colcon build --symlink-install
echo "source ~/pathsense_ws/install/setup.bash" >> ~/.bashrc     # only if it is not there yet
```

Then close the terminal and open a new one, so the new build is loaded.

Do a full practice run at home on the same laptop, with the charger plugged in.

## Run the demo

```bash
ros2 run pathsense_description demo.sh
```

Wait for `navigation is ready` (about 30–60 s). RViz opens with the ground-floor map.
At the `Room number / tour / lobby / list ...` prompt, type:

| Type | What happens |
|---|---|
| `17` (any room number) | plans the route on the graph and drives there |
| `list` | shows the room numbers of this floor |
| `lobby` | drives back to the entrance |
| `tour` | visits every room in an optimised order (long: use it only if there is time) |
| `unblock` | forgets corridors the navigator marked as blocked |
| `q` / `quit` (or Ctrl+C) | stops everything |

Good rooms to show on the ground floor: `17` (59 m), `35` (70 m), then `36` (8 m, next door), then `lobby`.

### What to point at in RViz

- **Grey map:** the college floor plan, used as the robot's map.
- **Blue/purple band along the walls:** the safety zone (costmap inflation). The planner keeps the
  path out of it, so the robot does not drive close to walls.
- **Graph nodes and edges:** the topological route graph; the chosen route is drawn in **green**.
- **Blue line:** the path Nav2 plans inside that route; **red dots:** the live LiDAR scan.

## Options

```bash
ros2 run pathsense_description demo.sh first             # first floor (e.g. room 107)
ros2 run pathsense_description demo.sh lower_ground      # lower ground floor
ros2 run pathsense_description demo.sh ground slam       # build the map live with SLAM instead
ros2 run pathsense_description demo.sh ground prior --gui       # also open the Gazebo 3D window (slower)
ros2 run pathsense_description demo.sh ground prior --cameras   # simulate the two cameras (slower)
ros2 run pathsense_description demo.sh ground prior --no-rviz   # no RViz (only for very slow laptops)
```

## If something goes wrong

| What you see | What to do |
|---|---|
| `Package 'pathsense_description' not found` | `source ~/pathsense_ws/install/setup.bash` (or open a new terminal after the `.bashrc` step) |
| `another Gazebo is still running` | run the demo command again: it stops leftovers first. If it repeats, reboot. |
| `timed out waiting for ...` | the last log lines are printed; full logs are in `~/.pathsense/logs/`. Run the command again. |
| The robot waits at one place | the navigator cancels after 45 s without progress, blocks that corridor and replans by itself |
| Everything is very slow | close the browser and other apps; do not use `--gui` or `--cameras` |

Do not close the terminal window with the X button while the demo runs: type `quit` or press
Ctrl+C, so everything stops cleanly.
