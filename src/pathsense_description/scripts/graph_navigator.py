#!/usr/bin/env python3
"""Topological (node + edge) route following with Nav2.

Draws the route graph in RViz (/topo_markers), plans the route on the graph (A*, with an
optional risk term), shows it (/topo_route) and drives it with Nav2 (NavigateThroughPoses).
If Nav2 gives up on a leg (e.g. a corridor that the plan shows open is blocked), the
graph edge where the robot got stuck is blocked and the route is planned again from where
the robot is (graph-level replanning).

    ros2 run pathsense_description graph_navigator.py               # interactive, first floor
    ros2 run pathsense_description graph_navigator.py --room 125    # one or more rooms
    ros2 run pathsense_description graph_navigator.py --tour        # every room, back to lobby
    ros2 run pathsense_description graph_navigator.py \\
        --graph <share>/config/auto/ground_graph.yaml \\
        --risk-map <share>/maps/ground_prior.yaml --risk-lambda 0.5 --localizer amcl

--localizer slam  (default) with slam_nav.launch.py or nav_experiment.launch.py mode:=slam|hybrid
--localizer amcl  with nav_experiment.launch.py mode:=prior

Interactive mode: type a room number (e.g. 125), 'tour', 'lobby', 'stop', 'list' or 'q',
click near a room node in RViz with the "Publish Point" tool, or use the phone remote
(phone_remote.launch.py), which sends the same commands on /robot_command.
Status for the phone is published on /robot_status, the room list on /robot_rooms.
"""
import argparse
import json
import math
import os
import select
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, Float64, String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

try:
    from pathsense_core.graph import RouteGraph
    from pathsense_core.grid import Grid
    from pathsense_core.risk import RiskField
except ImportError:   # running from the source tree without colcon install
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from pathsense_core.graph import RouteGraph
    from pathsense_core.grid import Grid
    from pathsense_core.risk import RiskField

ARM_FOLDED = 3.0
PAUSE_IN_ROOM = 2.0
BIG_NODES = ('room', 'lobby', 'stair')

C_EDGE = ColorRGBA(r=0.62, g=0.52, b=1.0, a=1.0)       # purple edges
C_BLOCKED = ColorRGBA(r=1.0, g=0.1, b=0.1, a=1.0)      # red = edge blocked at run time
C_NODE = ColorRGBA(r=0.0, g=0.85, b=0.1, a=1.0)        # green nodes
C_SMALL = ColorRGBA(r=0.0, g=0.55, b=0.1, a=1.0)       # corridor / door nodes
C_VISITED = ColorRGBA(r=0.15, g=0.45, b=1.0, a=1.0)    # blue = visited room
C_TARGET = ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0)       # yellow = current goal
C_TEXT = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)         # white labels (dark RViz background)


def yaw_quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class GraphNavigator(BasicNavigator):
    def __init__(self, graph_file, risk_map=None, risk_lambda=0.0, max_replans=3, node_name='graph_navigator'):
        super().__init__(node_name=node_name)
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.g = RouteGraph.load(graph_file)
        if risk_map and risk_lambda > 0:
            self.g.apply_risk(RiskField(Grid.load(risk_map)), risk_lambda)
            self.get_logger().info(f'Risk-aware routing: lambda = {risk_lambda} on {os.path.basename(risk_map)}')
        self.rooms = self.g.rooms()
        self.nodes = self.g.nodes
        self.max_replans = max_replans
        self.current = 'lobby'
        self.visited = set()
        self.target = None
        self.last_xy = (0.0, 0.0)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.marker_pub = self.create_publisher(MarkerArray, '/topo_markers', latched)
        self.route_pub = self.create_publisher(Path, '/topo_route', latched)
        self.arm_l = self.create_publisher(Float64, '/arm_left/cmd_pos', 10)
        self.arm_r = self.create_publisher(Float64, '/arm_right/cmd_pos', 10)
        self.clicks = []
        self.create_subscription(PointStamped, '/clicked_point', lambda m: self.clicks.append(m), 10)

        # phone remote / external commands and status
        self.commands = []
        self.abort = False
        self.status_text = 'Idle: at lobby'
        self.last_phone = 0.0
        # live global costmap (plan + what the LiDAR sees): waypoints inside new obstacles are dropped
        self.costmap = None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda m: setattr(self, 'costmap', m), 1)
        self.create_subscription(String, '/robot_command', lambda m: self.commands.append(m.data.strip()), 10)
        self.create_subscription(Twist, '/cmd_vel_phone', self.on_phone, 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)
        self.rooms_pub = self.create_publisher(String, '/robot_rooms', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(1.0, self.publish_status)

    # ------------------------------------------------------------ status / pose
    def on_phone(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.last_phone = time.time()

    def set_status(self, text):
        self.status_text = text
        self.publish_status()

    def publish_status(self):
        text = self.status_text
        if time.time() - self.last_phone < 1.0:
            text = 'Manual: phone driving' + (' (automation paused)' if self.target else '')
        self.status_pub.publish(String(data=text))
        self.rooms_pub.publish(String(data=json.dumps(['lobby'] + self.rooms)))

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------ graph helpers (kept for callers)
    def xy(self, n):
        return self.g.xy(n)

    def route(self, start, goal):
        return self.g.route(start, goal)

    def nearest(self, x, y, kinds=None):
        return self.g.nearest(x, y, kinds)

    def tour_order(self, rooms, start='lobby'):
        return self.g.tour_order(rooms, start)

    # ------------------------------------------------------------ RViz
    def publish_graph(self):
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()
        ma.markers.append(Marker(action=Marker.DELETEALL))
        for ns, blocked in (('edges', False), ('blocked', True)):
            m = Marker(type=Marker.LINE_LIST, ns=ns, id=0, action=Marker.ADD)
            m.header.frame_id, m.header.stamp = 'map', now
            m.scale.x = 0.10 if not blocked else 0.25
            m.color = C_BLOCKED if blocked else C_EDGE
            m.pose.orientation.w = 1.0
            for key, e in self.g.edges.items():
                if (key in self.g.blocked) != blocked:
                    continue
                pl = e['polyline']
                for p, q in zip(pl, pl[1:]):
                    m.points.append(Point(x=p[0], y=p[1], z=0.05))
                    m.points.append(Point(x=q[0], y=q[1], z=0.05))
            if m.points:
                ma.markers.append(m)

        for i, (n, v) in enumerate(self.g.nodes.items()):
            big = v['type'] in BIG_NODES
            m = Marker(type=Marker.SPHERE if v['type'] != 'stair' else Marker.CUBE, ns='nodes', id=i,
                       action=Marker.ADD)
            m.header.frame_id, m.header.stamp = 'map', now
            m.pose.position.x, m.pose.position.y, m.pose.position.z = v['x'], v['y'], 0.1
            m.pose.orientation.w = 1.0
            s = 0.55 if big else 0.18
            m.scale.x = m.scale.y = m.scale.z = s
            m.color = C_TARGET if n == self.target else C_VISITED if n in self.visited else C_NODE if big else C_SMALL
            ma.markers.append(m)
            if big:
                t = Marker(type=Marker.TEXT_VIEW_FACING, ns='labels', id=i, action=Marker.ADD)
                t.header.frame_id, t.header.stamp = 'map', now
                t.pose.position.x, t.pose.position.y, t.pose.position.z = v['x'], v['y'] + 0.6, 0.6
                t.pose.orientation.w = 1.0
                t.scale.z = 0.7
                t.color = C_TEXT
                t.text = n
                ma.markers.append(t)
        self.marker_pub.publish(ma)

    def publish_route(self, path_nodes):
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        pl = self.g.route_polyline(path_nodes)
        for (ax, ay), (bx, by) in zip(pl, pl[1:]):
            yaw = math.atan2(by - ay, bx - ax)
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = ax, ay, 0.08
            ps.pose.orientation.z, ps.pose.orientation.w = yaw_quat(yaw)
            p.poses.append(ps)
        self.route_pub.publish(p)

    # ------------------------------------------------------------ driving
    def fold_arms(self):
        # wait (up to 15 s) until the Gazebo bridge is listening, otherwise the command is lost
        t_end = time.time() + 15.0
        while (self.arm_l.get_subscription_count() == 0 or self.arm_r.get_subscription_count() == 0) \
                and time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
        for _ in range(20):
            self.arm_l.publish(Float64(data=ARM_FOLDED))
            self.arm_r.publish(Float64(data=ARM_FOLDED))
            rclpy.spin_once(self, timeout_sec=0.1)

    def poses_for(self, path_nodes):
        # only the corners of the route (plus a pose every 8 m): Nav2 replans every segment
        # once per second, so fewer poses keep the planner cheap on a slow laptop
        pts = self.g.key_waypoints(path_nodes)
        prev = self.g.xy(path_nodes[0])
        stamp = self.get_clock().now().to_msg()
        poses = []
        for (x, y) in pts:
            yaw = math.atan2(y - prev[1], x - prev[0])
            ps = PoseStamped()
            ps.header.frame_id, ps.header.stamp = 'map', stamp
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.z, ps.pose.orientation.w = yaw_quat(yaw)
            poses.append(ps)
            prev = (x, y)
        return self._free_poses(poses)

    BLOCKED_COST = 99    # costmap value (0-100) from which a waypoint counts as inside an obstacle

    def _free_poses(self, poses):
        """Drop intermediate waypoints that the live costmap shows inside an obstacle (furniture,
        boxes, people: anything that is not on the floor plan). Nav2 cannot plan *to* such a
        pose and would give up on the whole route, although it can plan *around* it."""
        m = self.costmap
        if m is None or len(poses) < 2:
            return poses
        info = m.info
        keep = []
        for ps in poses[:-1]:                     # the final goal stays: NavFn has a goal tolerance
            c = int((ps.pose.position.x - info.origin.position.x) / info.resolution)
            r = int((ps.pose.position.y - info.origin.position.y) / info.resolution)
            if 0 <= c < info.width and 0 <= r < info.height and \
                    m.data[r * info.width + c] >= self.BLOCKED_COST:
                self.get_logger().info(f'  waypoint ({ps.pose.position.x:.1f}, {ps.pose.position.y:.1f}) '
                                       'is inside an obstacle that is not on the plan: skipped')
                continue
            keep.append(ps)
        return keep + poses[-1:]

    def go_to(self, goal, timeout=None, on_feedback=None):
        """Drive to `goal` along the graph. Returns a dict with the outcome:
        success, reason, route_m (planned graph length), replans, recoveries, nav_s (sim time)."""
        info = {'goal': goal, 'success': False, 'reason': '', 'route_m': math.nan, 'route_cost': math.nan,
                'replans': 0, 'recoveries': 0, 'nav_s': 0.0}
        t_start = self.sim_now()
        pos = self.robot_xy()
        if pos is not None:                       # start from wherever the robot really is
            self.current = self._start_node(pos, goal)
        while True:
            path_nodes, cost = self.g.route(self.current, goal)
            if path_nodes is None:
                self.get_logger().error(f'No route to {goal}')
                info['reason'] = 'no_route'
                break
            if info['replans'] == 0:
                st = self.g.route_stats(path_nodes)
                info['route_m'], info['route_cost'] = st['length'], st['cost']
            if len(path_nodes) < 2:
                self.get_logger().info(f'Already at {goal}')
                info['success'], info['reason'] = True, 'already_there'
                break
            self.target = goal
            self.publish_graph()
            self.publish_route(path_nodes)
            length = self.g.route_stats(path_nodes)['length']
            hops = ' -> '.join(n for n in path_nodes if self.g.nodes[n]['type'] in BIG_NODES)
            self.get_logger().info(f'Route {self.current} -> {goal}: {len(path_nodes)} nodes, {length:.1f} m  ({hops})')
            result, rec = self._drive(self.poses_for(path_nodes), goal, length, t_start, timeout, on_feedback)
            info['recoveries'] += rec
            if result == 'stopped':
                info['reason'] = 'stopped'
                break
            if result == 'timeout':
                info['reason'] = 'timeout'
                break
            if result == TaskResult.SUCCEEDED:
                info['success'], info['reason'] = True, 'ok'
                self.current = goal
                if self.g.nodes[goal]['type'] == 'room':
                    self.visited.add(goal)
                break
            # Nav2 gave up. First retry the same route once: the costmap has now seen the
            # obstacle, so waypoints inside it are dropped. Then block the edge and replan.
            if not info.get('retried'):
                info['retried'] = True
                self.get_logger().warn('Nav2 could not follow the route: retrying it without '
                                       'waypoints that are now inside obstacles')
                pos = self.robot_xy() or self.last_xy
                self.current = self._start_node(pos, goal)
                continue
            if info['replans'] >= self.max_replans:
                info['reason'] = 'nav2_failed'
                break
            x, y = self.robot_xy() or self.last_xy
            edge = self._stuck_edge(path_nodes, x, y)
            if edge is None:
                info['reason'] = 'nav2_failed'
                break
            self.g.blocked.add(frozenset(edge))
            info['replans'] += 1
            info['retried'] = False
            self.current = self._start_node((x, y), goal)
            self.get_logger().warn(f'Stuck near edge {edge[0]} - {edge[1]}: blocked it, replanning '
                                   f'({info["replans"]}/{self.max_replans})')
        info['nav_s'] = self.sim_now() - t_start
        self.target = None
        if not info['success']:
            pos = self.robot_xy() or self.last_xy
            self.current = self.g.nearest(*pos)
            if info['reason'] == 'stopped':
                self.get_logger().info(f'Stopped before {goal}; robot is near node {self.current}')
                self.set_status(f'Stopped: route to {goal} cancelled')
            else:
                self.get_logger().warn(f'Could not reach {goal} ({info["reason"]}); robot is near node {self.current}')
                self.set_status(f'Failed: could not reach {goal}')
        else:
            self.set_status(f'Idle: at {goal}')
        self.publish_graph()
        return info

    def _start_node(self, xy, goal, k=6):
        """Nearest graph node to the robot that still has a route to the goal (after an edge
        is blocked, the very nearest node can be cut off on the far side of the block)."""
        near = sorted(self.g.nodes, key=lambda n: math.dist(self.g.xy(n), xy))[:k]
        for n in near:
            if self.g.route(n, goal)[0] is not None:
                return n
        return near[0]

    def _stuck_edge(self, path_nodes, x, y):
        """Route edge closest to the robot, ahead of the last node the robot passed."""
        from pathsense_core.graph import point_segment_distance
        best, arg = math.inf, None
        for a, b in zip(path_nodes, path_nodes[1:]):
            e = self.g.edge(a, b)
            pl = e['polyline']
            d = min(point_segment_distance((x, y), p, q) for p, q in zip(pl, pl[1:]))
            if d < best:
                best, arg = d, (a, b)
        return arg if best < 3.0 else None

    STALL_S = 45.0       # sim seconds without 0.3 m of progress -> give up on this route
    STALL_M = 0.3

    def _drive(self, poses, goal, length, t_start, timeout, on_feedback):
        self.goThroughPoses(poses)
        last, recoveries = 0.0, 0
        best_left, t_best, anchor = math.inf, self.sim_now(), None
        self.set_status(f'Going to {goal}: {length:.1f} m')
        while not self.isTaskComplete():
            if 'stop' in self.commands:
                self.commands = [c for c in self.commands if c != 'stop']
                self.cancelTask()
                self.abort = True
                self.set_status('Stopped: automation cancelled')
                self.get_logger().warn('Stop command received, route cancelled')
                return 'stopped', recoveries
            if timeout and self.sim_now() - t_start > timeout:
                self.cancelTask()
                return 'timeout', recoveries
            fb = self.getFeedback()
            if fb is not None:
                cp = getattr(fb, 'current_pose', None)
                if cp is not None:
                    self.last_xy = (cp.pose.position.x, cp.pose.position.y)
                recoveries = max(recoveries, int(getattr(fb, 'number_of_recoveries', 0)))
                # stall watchdog: Nav2 can keep retrying (or turn on the spot) for minutes
                # without getting anywhere; hand the problem back to graph-level replanning.
                # Progress = closer to the goal, or moved (a detour); 0.0 m means no path yet.
                left = fb.distance_remaining
                moved = anchor is not None and self.last_xy is not None and \
                    math.dist(anchor, self.last_xy) > 2 * self.STALL_M
                if (0.0 < left < best_left - self.STALL_M) or moved or anchor is None:
                    if left > 0.0:
                        best_left = min(best_left, left)
                    t_best, anchor = self.sim_now(), self.last_xy
                elif self.sim_now() - t_best > self.STALL_S:
                    self.get_logger().warn(f'  no progress for {self.STALL_S:.0f} s '
                                           f'({fb.distance_remaining:.1f} m left, {recoveries} Nav2 recoveries): '
                                           'cancelling this route')
                    self.cancelTask()
                    return 'stalled', recoveries
                self.status_text = f'Going to {goal}: {fb.distance_remaining:.1f} m left'
                if on_feedback:
                    on_feedback(fb)
                if time.time() - last > 3.0:
                    left = getattr(fb, 'number_of_poses_remaining', '?')
                    self.get_logger().info(f'  to {goal}: {fb.distance_remaining:5.1f} m, {left} poses left, '
                                           f'{recoveries} recoveries')
                    last = time.time()
        return self.getResult(), recoveries

    def visit(self, rooms):
        failed = []
        self.abort = False
        for i, r in enumerate(rooms, 1):
            if self.abort:
                break
            self.get_logger().info(f'[{i}/{len(rooms)}] Room {r}')
            if self.go_to(r)['success']:
                self.get_logger().info(f'  inside room {r}')
                t_end = time.time() + PAUSE_IN_ROOM
                while time.time() < t_end:
                    rclpy.spin_once(self, timeout_sec=0.1)
            else:
                failed.append(r)
        return failed

    def tour(self):
        order, length = self.g.tour_order(self.rooms, self.current)
        self.get_logger().info(f'Tour of {len(order)} rooms, about {length:.0f} m on the graph: {" ".join(order)}')
        t0 = time.time()
        failed = self.visit(order)
        if self.abort:
            return
        self.go_to('lobby')
        self.get_logger().info(f'Tour finished in {(time.time() - t0) / 60:.1f} min. '
                               f'Visited {len(self.visited)}/{len(order)} rooms.')
        if failed:
            self.get_logger().warn('Could not reach: ' + ', '.join(failed))

    def handle_command(self, cmd):
        cmd = cmd.strip()
        if not cmd:
            return True
        if cmd in ('q', 'quit', 'exit'):
            return False
        if cmd == 'stop':
            self.set_status('Idle: nothing to stop')
        elif cmd == 'list':
            print('Rooms:', ' '.join(self.rooms))
        elif cmd == 'tour':
            self.tour()
        elif cmd == 'unblock':
            self.g.blocked.clear()
            self.publish_graph()
            print('All blocked edges cleared.')
        elif cmd in self.g.nodes and self.g.nodes[cmd]['type'] in BIG_NODES:
            self.visit([cmd]) if cmd != 'lobby' else self.go_to('lobby')
        else:
            print(f'Unknown "{cmd}". Type a room number, tour, lobby, list, unblock or q.')
        print('\nRoom number / tour / lobby / list / unblock / q  (or click a node in RViz with "Publish Point"): ',
              end='', flush=True)
        return True

    def interactive(self):
        print('\nRoom number / tour / lobby / list / unblock / q  (or click a node in RViz with "Publish Point"): ',
              end='', flush=True)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.clicks:
                c = self.clicks.pop()
                self.clicks.clear()
                n = self.g.nearest(c.point.x, c.point.y, kinds=BIG_NODES)
                if math.hypot(self.g.nodes[n]['x'] - c.point.x, self.g.nodes[n]['y'] - c.point.y) < 3.0:
                    print(f'\nClicked: {n}')
                    self.handle_command(n)
            while self.commands:
                c = self.commands.pop(0)
                print(f'\nPhone command: {c}')
                self.handle_command(c)
            ready, _, _ = select.select([sys.stdin], [], [], 0.0)
            if ready:
                line = sys.stdin.readline()
                if not line or not self.handle_command(line):
                    break


def add_common_args(ap):
    share = get_package_share_directory('pathsense_description')
    ap.add_argument('--graph', default=os.path.join(share, 'config', 'college_graph.yaml'))
    ap.add_argument('--risk-map', help='occupancy map used for the risk term (e.g. the plan prior)')
    ap.add_argument('--risk-lambda', type=float, default=0.0, help='risk weight lambda (0 = shortest route)')
    ap.add_argument('--localizer', default='slam', choices=['slam', 'amcl'],
                    help='slam: SLAM Toolbox gives map->odom; amcl: map_server + AMCL (prior-map mode)')
    ap.add_argument('--max-replans', type=int, default=3)
    return ap


def wait_for_nav2(nav, localizer):
    if localizer == 'amcl':
        nav.waitUntilNav2Active(localizer='amcl')
    else:
        nav.waitUntilNav2Active(localizer='robot_localization')   # SLAM gives map->odom, no AMCL


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--room', nargs='*', help='room number(s) to visit in this order')
    ap.add_argument('--tour', action='store_true', help='visit every room, then return to the lobby')
    add_common_args(ap)
    args, _ = ap.parse_known_args()

    rclpy.init()
    nav = GraphNavigator(args.graph, args.risk_map, args.risk_lambda, args.max_replans)
    nav.publish_graph()
    nav.get_logger().info(f'Graph: {len(nav.g.nodes)} nodes, {len(nav.rooms)} rooms. Waiting for Nav2 ...')
    nav.fold_arms()
    wait_for_nav2(nav, args.localizer)
    nav.publish_graph()
    nav.get_logger().info('Nav2 is active.')
    try:
        if args.tour:
            nav.tour()
        elif args.room:
            bad = [r for r in args.room if r not in nav.g.nodes]
            if bad:
                raise SystemExit(f'Unknown room(s): {bad}')
            nav.visit(args.room)
        else:
            nav.interactive()
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
