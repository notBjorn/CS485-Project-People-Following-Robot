#!/usr/bin/env python3
"""Sample room_context's room against the robot's true room (room context evaluation).

Every --period s of sim time (default 0.5 s: room_context publishes at 2 Hz) it writes
one CSV row: the robot's true position (Gazebo), the room that position is in, and the
latest room from each model's room_context (/room_eval/<tag>/room). Runs until the
route driver's log says the route ended, or --timeout.

True rooms, wall centre to wall centre (the same in all three worlds; the kitchen only
exists in World 3; places_turtlebot4_house.yaml):
  living x -1.4..3.6, y -2..2      dining   x 3.6..8.6,  y -2..2
  bedroom x -1.4..5.6, y 2..6      bathroom x 5.6..8.6,  y 2..6
  kitchen x 8.6..12.75, y -2..2
room_context's names (Living room, Dining room, Bedroom, Bathroom, Kitchen, Unknown)
are written as living, dining, bedroom, bathroom, kitchen, unknown.
"""

import argparse
import csv
import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from follow_test import GazeboPoses  # noqa: E402

ROOMS = [('living', (-1.4, 3.6), (-2.0, 2.0)), ('dining', (3.6, 8.6), (-2.0, 2.0)),
         ('bedroom', (-1.4, 5.6), (2.0, 6.0)), ('bathroom', (5.6, 8.6), (2.0, 6.0)),
         ('kitchen', (8.6, 12.75), (-2.0, 2.0))]
NAMES = {'Living room': 'living', 'Dining room': 'dining', 'Bedroom': 'bedroom',
         'Bathroom': 'bathroom', 'Kitchen': 'kitchen', 'Unknown': 'unknown'}
MODELS = ['household', 'coco']


def true_room(x, y):
    for name, (x0, x1), (y0, y1) in ROOMS:
        if x0 <= x <= x1 and y0 <= y <= y1:
            return name
    return 'outside'


class Scorer(Node):

    def __init__(self, args):
        super().__init__('room_scorer', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.args = args
        self.gz = GazeboPoses(args.world, [args.robot])
        self.latest = {m: None for m in MODELS}
        self.rows = []
        self.start = None
        for m in MODELS:
            self.create_subscription(String, f'/room_eval/{m}/room',
                                     lambda msg, m=m: self.latest.__setitem__(m, msg.data), 10)
        self.create_timer(args.period, self.sample)

    def sample(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        pose = self.gz.at(self.args.robot)
        if t <= 0 or pose is None or any(v is None for v in self.latest.values()):
            return
        if self.start is None:
            self.start = t
        row = {'t': round(t - self.start, 2), 'x': round(pose[0], 3), 'y': round(pose[1], 3),
               'true_room': true_room(pose[0], pose[1])}
        for m in MODELS:
            row[m] = NAMES.get(self.latest[m], self.latest[m])
        self.rows.append(row)


def route_ended(path):
    try:
        with open(path, errors='replace') as f:
            text = f.read()
    except OSError:
        return None
    for end in ('Route finished', 'Route stuck', 'Route timed out'):
        if end in text:
            return end
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--world', required=True)
    p.add_argument('--robot', default='tiago')
    p.add_argument('--driver-log', required=True)
    p.add_argument('--csv', required=True)
    p.add_argument('--period', type=float, default=0.5, help='sim s between samples')
    p.add_argument('--timeout', type=float, default=1200.0, help='wall s')
    args = p.parse_args()
    rclpy.init()
    node = Scorer(args)
    start = time.monotonic()
    end = None
    try:
        while time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            end = route_ended(args.driver_log)
            if end:
                break
    except KeyboardInterrupt:
        pass
    os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
    with open(args.csv, 'w', newline='') as f:
        fields = ['t', 'x', 'y', 'true_room'] + MODELS
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(node.rows)
    print(f'{len(node.rows)} samples; route ended: {end or "timeout"}')
    for m in MODELS:
        scored = [r for r in node.rows if r['true_room'] != 'outside']
        if scored:
            acc = sum(r[m] == r['true_room'] for r in scored) / len(scored)
            print(f'{m}: accuracy {100 * acc:.1f}%')
    node.gz.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
