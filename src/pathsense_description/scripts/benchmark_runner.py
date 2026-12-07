#!/usr/bin/env python3
"""Closed-loop navigation benchmark: drive a fixed sequence of rooms and log metrics.

Run with Gazebo + nav_experiment.launch.py already up (run_experiments.sh does all of it):

    ros2 run pathsense_description benchmark_runner.py --condition prior_graph \\
        --graph <share>/config/auto/ground_graph.yaml --localizer amcl \\
        --gt-map <share>/maps/ground_gt.yaml --legs 6 --seed 1 --out ~/pathsense_experiments/runs/x

--planner graph   route on the graph, drive it with NavigateThroughPoses (graph_navigator)
--planner direct  no graph: NavigateToPose straight to the room's coordinates
                  (the "SLAM only, nothing known" baseline)

The room sequence depends only on --seed and the graph's room list, so every condition
drives the same missions. Per leg it writes one row to <out>/legs.csv and the trajectory
(ground-truth /odom from Gazebo) to <out>/traj/leg_<k>.csv. At the end the map on
--map-topic is saved and scored against the ground truth (<out>/map_scores.json).
"""
import argparse
import csv
import json
import math
import os
import random
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from graph_navigator import GraphNavigator, add_common_args, wait_for_nav2, yaw_quat  # noqa: E402

try:
    from pathsense_core.grid import Grid
    from pathsense_core.metrics import map_scores, trajectory_stats
    from pathsense_core.risk import RiskField
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from pathsense_core.grid import Grid
    from pathsense_core.metrics import map_scores, trajectory_stats
    from pathsense_core.risk import RiskField

LEG_FIELDS = ['condition', 'floor', 'world', 'run', 'seed', 'leg', 'start', 'goal', 'planner', 'risk_lambda',
              'success', 'reason', 'nav_s', 'wall_s', 'route_m', 'path_length', 'min_clearance',
              'mean_clearance', 'time_near', 'mean_risk', 'contact', 'recoveries', 'replans', 'first_move_s']


class Benchmark(GraphNavigator):
    def __init__(self, args):
        super().__init__(args.graph, args.risk_map, args.risk_lambda, args.max_replans, node_name='benchmark_runner')
        self.args = args
        self.traj = []
        self.recording = False
        self.map_msg = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        if args.map_topic:
            self.create_subscription(OccupancyGrid, args.map_topic, self.on_map, latched)
        self.gt = Grid.load(args.gt_map)
        self.gt_field = RiskField(self.gt)

    def on_odom(self, msg):
        if self.recording:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            if not self.traj or t - self.traj[-1][0] >= 0.1:
                self.traj.append((t, p.x, p.y))

    def on_map(self, msg):
        self.map_msg = msg

    def go_direct(self, goal, timeout):
        """Baseline without graph: NavigateToPose to the room node."""
        info = {'goal': goal, 'success': False, 'reason': '', 'route_m': math.nan, 'route_cost': math.nan,
                'replans': 0, 'recoveries': 0, 'nav_s': 0.0}
        x, y = self.g.xy(goal)
        pos = self.robot_xy() or self.last_xy
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.z, ps.pose.orientation.w = yaw_quat(math.atan2(y - pos[1], x - pos[0]))
        t0 = self.sim_now()
        self.goToPose(ps)
        while not self.isTaskComplete():
            if timeout and self.sim_now() - t0 > timeout:
                self.cancelTask()
                info['reason'] = 'timeout'
                break
            fb = self.getFeedback()
            if fb is not None:
                info['recoveries'] = max(info['recoveries'], int(getattr(fb, 'number_of_recoveries', 0)))
        else:
            res = self.getResult()
            info['success'] = res == TaskResult.SUCCEEDED
            info['reason'] = 'ok' if info['success'] else 'nav2_failed'
        info['nav_s'] = self.sim_now() - t0
        if info['success']:
            self.current = goal
        return info

    def first_move_time(self, traj, t0):
        for t, x, y in traj:
            if math.hypot(x - traj[0][1], y - traj[0][2]) > 0.2:
                return t - t0
        return math.nan

    def run(self):
        a = self.args
        rooms = self.rooms
        rng = random.Random(a.seed)
        seq = rng.sample(rooms, min(a.legs, len(rooms)))
        if a.return_to_lobby:
            seq.append('lobby')
        os.makedirs(os.path.join(a.out, 'traj'), exist_ok=True)
        legs_csv = os.path.join(a.out, 'legs.csv')
        new = not os.path.exists(legs_csv)
        f = open(legs_csv, 'a', newline='')
        w = csv.DictWriter(f, fieldnames=LEG_FIELDS)
        if new:
            w.writeheader()
        self.get_logger().info(f'[{a.condition}] mission: lobby -> {" -> ".join(seq)}')
        start = 'lobby'
        ok_count = 0
        for k, goal in enumerate(seq):
            self.traj = []
            self.recording = True
            t_wall, t_sim = time.time(), self.sim_now()
            if a.planner == 'direct':
                info = self.go_direct(goal, a.leg_timeout)
            else:
                info = self.go_to(goal, timeout=a.leg_timeout)
            # let the last odometry arrive
            t_end = time.time() + 0.3
            while time.time() < t_end:
                rclpy.spin_once(self, timeout_sec=0.05)
            self.recording = False
            traj = np.asarray(self.traj) if self.traj else np.zeros((0, 3))
            np.savetxt(os.path.join(a.out, 'traj', f'leg_{k}.csv'), traj, delimiter=',', header='t,x,y', comments='')
            ts = trajectory_stats(traj, self.gt_field)
            row = {'condition': a.condition, 'floor': a.floor, 'world': a.world, 'run': a.run, 'seed': a.seed,
                   'leg': k, 'start': start, 'goal': goal, 'planner': a.planner, 'risk_lambda': a.risk_lambda,
                   'success': int(info['success']), 'reason': info['reason'],
                   'nav_s': round(info['nav_s'], 2), 'wall_s': round(time.time() - t_wall, 2),
                   'route_m': round(info['route_m'], 2) if not math.isnan(info['route_m']) else '',
                   'path_length': round(ts['path_length'], 2), 'min_clearance': round(ts['min_clearance'], 3),
                   'mean_clearance': round(ts['mean_clearance'], 3), 'time_near': round(ts['time_near'], 2),
                   'mean_risk': round(ts['mean_risk'], 3), 'contact': int(ts['contact']),
                   'recoveries': info['recoveries'], 'replans': info['replans'],
                   'first_move_s': round(self.first_move_time(self.traj, t_sim), 2) if self.traj else ''}
            w.writerow(row)
            f.flush()
            ok_count += info['success']
            self.get_logger().info(f'leg {k}: {start} -> {goal}: {"OK" if info["success"] else "FAIL " + info["reason"]}'
                                   f', {row["nav_s"]} s, {row["path_length"]} m, min clearance {row["min_clearance"]} m')
            if not info['success'] and a.stop_on_failure:
                break
            start = goal
            time.sleep(a.pause)
        f.close()
        self.save_map()
        self.get_logger().info(f'[{a.condition}] done: {ok_count}/{len(seq)} legs succeeded -> {a.out}')
        return ok_count, len(seq)

    def save_map(self):
        a = self.args
        if not a.map_topic:
            return
        t_end = time.time() + 5.0
        while self.map_msg is None and time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.map_msg is None:
            self.get_logger().warn(f'no map received on {a.map_topic}; map not scored')
            return
        m = Grid.from_msg(self.map_msg)
        m.save(os.path.join(a.out, 'map_final.yaml'), f'{a.map_topic} at the end of {a.condition} run {a.run}')
        sc = map_scores(m, self.gt)
        sc.update({'condition': a.condition, 'floor': a.floor, 'world': a.world, 'run': a.run, 'seed': a.seed,
                   'map_topic': a.map_topic})
        json.dump(sc, open(os.path.join(a.out, 'map_scores.json'), 'w'), indent=1)
        self.get_logger().info('map vs ground truth: ' + ', '.join(f'{k} {v:.3f}' for k, v in sc.items()
                                                                     if isinstance(v, float)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument('--condition', required=True, help='label, e.g. slam_direct, prior_graph, hybrid_graph')
    ap.add_argument('--planner', default='graph', choices=['graph', 'direct'])
    ap.add_argument('--gt-map', required=True, help='ground-truth map of the world being simulated')
    ap.add_argument('--map-topic', default='/map', help="map to score at the end ('' = none)")
    ap.add_argument('--floor', default='')
    ap.add_argument('--world', default='')
    ap.add_argument('--run', type=int, default=1, help='1 = first run in this world, 2 = second run, ...')
    ap.add_argument('--legs', type=int, default=6)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--leg-timeout', type=float, default=300.0, help='sim seconds per leg')
    ap.add_argument('--return-to-lobby', action='store_true')
    ap.add_argument('--stop-on-failure', action='store_true')
    ap.add_argument('--pause', type=float, default=1.0)
    ap.add_argument('--out', required=True)
    args, _ = ap.parse_known_args()
    args.out = os.path.expanduser(args.out)
    os.makedirs(args.out, exist_ok=True)
    json.dump(vars(args), open(os.path.join(args.out, 'args.json'), 'w'), indent=1)

    rclpy.init()
    b = Benchmark(args)
    b.fold_arms()
    wait_for_nav2(b, args.localizer)
    code = 1
    try:
        ok, n = b.run()
        code = 0 if ok == n else 2
    except KeyboardInterrupt:
        b.cancelTask()
    finally:
        b.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
