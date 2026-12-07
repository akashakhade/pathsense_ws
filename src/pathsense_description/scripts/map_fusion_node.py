#!/usr/bin/env python3
"""Fuse the floor-plan prior with the live SLAM map and keep numbered map versions.

Subscribes  /map            (nav_msgs/OccupancyGrid from SLAM Toolbox)
Publishes   /fused_map      (transient local) - plan where not yet seen, SLAM where seen
            /prior_map      (transient local) - the prior in the SLAM frame, for RViz
            /fusion/status  (std_msgs/String, JSON) - alignment estimate and map statistics
Service     ~/save          (std_srvs/Trigger)  - save the fused map as a new version
On shutdown the fused map is saved as a new version too (parameter save_on_exit).

Parameters
  prior_map       YAML of the prior (plan) map
  prior_x/y/yaw   transform prior -> SLAM `map` frame (identity in simulation, because the
                  robot spawns at the lobby that is the prior's origin)
  align           true: estimate the transform from the data and USE it
  check_alignment true: estimate it but keep the given transform (reported in the status;
                  in simulation this measures the alignment error, since the truth is identity)
  publish_period  seconds between fused-map updates
  save_dir, name  map versions are saved as <save_dir>/<name>_v<N>.yaml
"""
import json
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

try:
    from pathsense_core import fusion
    from pathsense_core.grid import Grid
except ImportError:
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from pathsense_core import fusion
    from pathsense_core.grid import Grid


class MapFusion(Node):
    def __init__(self):
        super().__init__('map_fusion')
        p = self.declare_parameter
        self.prior_path = p('prior_map', '').value
        self.T = (p('prior_x', 0.0).value, p('prior_y', 0.0).value, p('prior_yaw', 0.0).value)
        self.align = p('align', False).value
        self.check = p('check_alignment', True).value
        self.period = p('publish_period', 2.0).value
        self.save_dir = os.path.expanduser(p('save_dir', '~/.pathsense/maps').value)
        self.name = p('name', 'fused').value
        self.save_on_exit = p('save_on_exit', True).value
        self.align_every = p('align_every', 30.0).value
        if not self.prior_path:
            raise SystemExit('map_fusion: parameter prior_map is required')
        self.prior = Grid.load(self.prior_path)
        self.get_logger().info(f'Prior {os.path.basename(self.prior_path)}: {self.prior.shape[1]}x{self.prior.shape[0]} '
                               f'cells at {self.prior.res} m')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.fused_pub = self.create_publisher(OccupancyGrid, '/fused_map', latched)
        self.prior_pub = self.create_publisher(OccupancyGrid, '/prior_map', latched)
        self.status_pub = self.create_publisher(String, '/fusion/status', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_service(Trigger, '~/save', self.on_save)
        self.slam = None
        self.slam_stamp = None
        self.fused = None
        self.last_align = -1e9
        self.alignment = None
        self.dirty = False
        self.create_timer(self.period, self.update)
        # until SLAM has a map, Nav2 plans on the prior alone
        self.publish(fusion.transform_grid(self.prior, *self.T), self.prior_pub)
        self.publish(fusion.transform_grid(self.prior, *self.T), self.fused_pub)

    def on_map(self, msg):
        try:
            self.slam = Grid.from_msg(msg)
            self.slam_stamp = msg.header.stamp
            self.dirty = True
        except ValueError as e:
            self.get_logger().error(str(e))

    def publish(self, grid, pub):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        pub.publish(grid.fill_msg(msg))

    def update(self):
        if not self.dirty or self.slam is None:
            return
        self.dirty = False
        t0 = time.perf_counter()
        now = time.monotonic()
        if (self.align or self.check) and now - self.last_align > self.align_every \
                and self.slam.occupied().sum() > 400:
            self.alignment = fusion.estimate_alignment(self.prior, self.slam, init=self.T)
            self.last_align = now
            if self.align and self.alignment['inliers'] > 0.5:
                self.T = (self.alignment['x'], self.alignment['y'], self.alignment['yaw'])
        self.fused = fusion.fuse(self.prior, self.slam, self.T)
        self.publish(self.fused, self.fused_pub)
        st = {'fuse_ms': round(1000 * (time.perf_counter() - t0), 1),
              'slam_known_cells': int((self.slam.data != -1).sum()),
              'fused_cells': int(self.fused.data.size),
              'T': [round(v, 4) for v in self.T]}
        if self.alignment:
            st['alignment'] = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in self.alignment.items()}
        self.status_pub.publish(String(data=json.dumps(st)))

    def save(self):
        if self.slam is not None:
            self.fused = fusion.fuse(self.prior, self.slam, self.T)
        if self.fused is None:
            return None, 0
        path, n = fusion.save_version(
            self.fused, self.save_dir, self.name,
            f'Fused plan + SLAM map (map_fusion_node) from {os.path.basename(self.prior_path)}\n'
            f'prior -> map transform: {[round(v, 4) for v in self.T]}')
        print(f'[map_fusion] saved fused map version {n}: {path}', flush=True)
        return path, n

    def on_save(self, req, resp):
        path, n = self.save()
        resp.success = path is not None
        resp.message = path or 'no fused map yet'
        return resp


def main():
    rclpy.init()
    node = MapFusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node.save_on_exit:
            node.save()          # no publishing here: the context may already be shut down
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
