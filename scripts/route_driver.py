#!/usr/bin/env python3
"""Drive the robot along a fixed route through the house (room context evaluation).

Steers on the robot's true pose from Gazebo (follow_test.GazeboPoses), so every run
drives the same path regardless of odometry drift. It turns on the spot towards the
next waypoint when it is more than --turn-in-place rad off, else drives at --speed with
a proportional turn, and publishes geometry_msgs/TwistStamped on /cmd_vel (TIAGo's
tiago_base_relay passes it to the base). Prints 'Route finished' at the end, or
'Route stuck' if the robot makes no progress for --stuck-s seconds.

With --hop-thresholds (World 1), a robot stuck within 0.7 m of a door threshold for
--hop-after-s seconds is moved HOP_M (0.95 m) on with Gazebo's set_pose: TIAGo's base cannot
climb World 1's 1.5 cm thresholds. Each hop is printed, and the total at the end.

Routes start at the world origin (the robot's spawn, facing +x) and follow the
person's house lap (config/human_waypoints_house.yaml), which keeps every leg at least
0.45 m from walls and furniture in all three worlds:
  house    living room, bedroom loop, dining room, bathroom loop, back to the living room
           (Worlds 1 and 2: no kitchen)
  kitchen  the same, plus the kitchen loop (World 3)
"""

import argparse
import math
import os
import subprocess
import sys
import time

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from follow_test import GazeboPoses  # noqa: E402

LAP = [(0.3, 1.47), (1.05, 1.47),                      # living room, north of the couch
       (1.05, 2.9), (1.7, 3.3), (1.7, 5.0),            # bedroom door, bedroom loop
       (-0.1, 5.0), (-0.1, 3.1), (1.05, 2.9),
       (1.05, 1.47), (2.7, 1.47), (2.7, 0.0),          # back out, round the couch
       (4.2, 0.0), (4.2, -1.5), (8.0, -1.5), (8.0, 1.2),   # arch, dining room
       'kitchen', (9.4, 1.2), (11.3, 1.2), (11.3, -0.8), (9.4, -0.8), (9.4, 1.2), 'end',
       (7.05, 1.45), (7.05, 2.9),                      # bathroom door
       (6.15, 3.4), (6.15, 4.5), (7.4, 4.5), (7.4, 3.4), (7.05, 2.9),
       (7.05, 1.45), (4.2, 1.45), (4.2, 0.0),          # dining room, arch
       (2.7, 0.0), (2.7, -1.5), (0.0, -1.5)]           # living room

# World 1's door thresholds (world1_empty.sdf): bedroom door, bathroom door, dining arch.
THRESHOLDS = [(1.05, 2.0), (7.05, 2.0), (3.6, 0.0)]
# Far enough to clear a threshold (0.32 m long, with ramps) plus TIAGo's 0.27 m radius from
# where it stops, about 0.33 m before the threshold's centre.
HOP_M = 0.95


def route(name):
    out, in_kitchen = [], False
    for p in LAP:
        if p in ('kitchen', 'end'):
            in_kitchen = p == 'kitchen'
        elif name == 'kitchen' or not in_kitchen:
            out.append(p)
    return out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Driver(Node):

    def __init__(self, args):
        super().__init__('route_driver', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.args = args
        self.points = route(args.route)
        self.index = 0
        self.gz = GazeboPoses(args.world, [args.robot])
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.best = None            # (index, distance) of the best progress so far
        self.best_time = None
        self.done = None
        self.hops = 0
        self.create_timer(0.05, self.step)
        self.get_logger().info(f'{len(self.points)} waypoints ({args.route}): ' + ' -> '.join(
            f'({x:g}, {y:g})' for x, y in self.points))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        self.pub.publish(msg)

    def hop_over(self, x, y, gx, gy, t):
        """Stuck at a door threshold: move the robot HOP_M on, towards the waypoint.

        TIAGo's base cannot climb World 1's 1.5 cm thresholds (it stops against the ramp
        at any speed), so the robot is placed just past it with Gazebo's set_pose service.
        Only used with --hop-thresholds; every hop is printed and counted."""
        near = [c for c in THRESHOLDS if math.dist((x, y), c) < 0.7]
        if not near:
            return False
        heading = math.atan2(gy - y, gx - x)
        nx, ny = x + HOP_M * math.cos(heading), y + HOP_M * math.sin(heading)
        req = (f'name: "{self.args.robot}", position: {{x: {nx:.3f}, y: {ny:.3f}, z: 0.0}}, '
               f'orientation: {{z: {math.sin(heading / 2):.6f}, w: {math.cos(heading / 2):.6f}}}')
        ok = subprocess.run(
            ['gz', 'service', '-s', f'/world/{self.args.world}/set_pose', '--reqtype',
             'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
            capture_output=True, text=True).stdout.strip()
        self.hops += 1
        print(f'[{t:.1f} s] Threshold hop {self.hops}: stuck at ({x:.2f}, {y:.2f}) by the '
              f'threshold at {near[0]}, moved to ({nx:.2f}, {ny:.2f}) [{ok}]', flush=True)
        return True

    def step(self):
        if self.done:
            self.send(0.0, 0.0)
            return
        pose = self.gz.at(self.args.robot)
        t = self.now()
        if pose is None or t <= 0:
            return
        x, y, yaw = pose
        gx, gy = self.points[self.index]
        d = math.hypot(gx - x, gy - y)
        if d < self.args.tolerance:
            print(f'[{t:.1f} s] waypoint {self.index + 1}/{len(self.points)} ({gx:g}, {gy:g})',
                  flush=True)
            self.index += 1
            if self.index == len(self.points):
                self.done = 'Route finished'
                print(f'[{t:.1f} s] Route finished', flush=True)
                self.send(0.0, 0.0)
                return
            gx, gy = self.points[self.index]
            d = math.hypot(gx - x, gy - y)
        # progress watchdog
        if self.best is None or self.index > self.best[0] or d < self.best[1] - 0.05:
            self.best, self.best_time = (self.index, d), t
        elif (self.args.hop_thresholds and t - self.best_time > self.args.hop_after_s
              and self.hop_over(x, y, gx, gy, t)):
            self.best, self.best_time = None, t
            return
        elif t - self.best_time > self.args.stuck_s:
            self.done = 'Route stuck'
            print(f'[{t:.1f} s] Route stuck at waypoint {self.index + 1} ({gx:g}, {gy:g}), '
                  f'robot at ({x:.2f}, {y:.2f})', flush=True)
            self.send(0.0, 0.0)
            return
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        w = max(-self.args.max_turn, min(self.args.max_turn, 1.5 * err))
        v = 0.0 if abs(err) > self.args.turn_in_place else min(self.args.speed, 0.8 * d + 0.05)
        self.send(v, w)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--world', required=True)
    p.add_argument('--robot', default='tiago')
    p.add_argument('--route', choices=['house', 'kitchen'], required=True)
    p.add_argument('--speed', type=float, default=0.3, help='m/s')
    p.add_argument('--max-turn', type=float, default=0.6, help='rad/s')
    p.add_argument('--turn-in-place', type=float, default=0.35, help='rad')
    p.add_argument('--tolerance', type=float, default=0.15, help='m')
    p.add_argument('--stuck-s', type=float, default=30.0)
    p.add_argument('--timeout', type=float, default=900.0, help='wall s')
    p.add_argument('--hop-thresholds', action='store_true',
                   help='World 1: lift the robot over a door threshold it is stuck at')
    p.add_argument('--hop-after-s', type=float, default=4.0)
    args = p.parse_args()
    rclpy.init()
    node = Driver(args)
    start = time.monotonic()
    try:
        while not node.done and time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
        for _ in range(10):
            node.send(0.0, 0.0)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    if not node.done:
        print('Route timed out', flush=True)
    print(f'Threshold hops: {node.hops}', flush=True)
    node.gz.stop()
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if node.done == 'Route finished' else 2)


if __name__ == '__main__':
    main()
