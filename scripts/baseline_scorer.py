#!/usr/bin/env python3
"""Score one following run (camera/RGB or UWB follower) against Gazebo's true poses.

Started by scripts/rgb_baseline.sh just as the target person starts walking. It reads
the true poses of the robot and the people from Gazebo (/world/<world>/dynamic_pose/info,
via follow_test.GazeboPoses) and the follower's target (--target-topic,
geometry_msgs/PointStamped in base_link): person_tracker's /person/target for the camera
(20 Hz while it has a target), uwb_localizer's /uwb/person for UWB (30 Hz). For UWB,
an estimate only counts while /uwb/person_uncertainty is at most --max-uncertainty
(0.4 m, the follower's max_uncertainty_m): above that the follower ignores it, so for
the follower the person is lost either way.

Metrics (paper, Sec. III, baseline protocol):
  losses             times the target stopped being published for more than --loss-gap s
                     (person_tracker drops a target 2 s after its last detection)
  losses_per_min     losses / run length in minutes
  reacquire_s        how long each loss lasted, until a target was published again
  unrecovered        1 if the run ended during a loss
  dist_mean/std      robot-to-target distance, centre to centre, from Gazebo (m)
  tracking_pct       share of the run with a published target
  wrong_switches     times the published target changed to the other person
  on_other_pct       share of target messages that were the other person
  success            the lap was finished and, at the end, the robot was within
                     --success-dist of the target and following them
  det_ms_per_frame   person_detector's YOLO time per frame (from its 5 s log lines;
                     camera only)
  det_fps            frames it processed per second (camera only)
  det_cpu_pct        CPU use of the perception node (--cost-process: person_detector for
                     the camera, uwb_localizer for UWB) over the run (% of one core)

Writes a per-sample CSV (--csv, 10 Hz sim time) and appends one summary row (--summary).
"""

import argparse
import csv
import math
import os
import re
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from follow_test import GazeboPoses  # noqa: E402

SUMMARY_FIELDS = [
    'condition', 'run', 'start', 'duration_s', 'lap_finished', 'losses', 'losses_per_min',
    'reacquire_mean_s', 'reacquire_max_s', 'unrecovered', 'dist_mean_m', 'dist_std_m',
    'tracking_pct', 'wrong_switches', 'on_other_pct', 'end_dist_m', 'end_following',
    'success', 'det_ms_per_frame', 'det_fps', 'det_cpu_pct', 'bag']


def proc_cpu_seconds(pid):
    with open(f'/proc/{pid}/stat') as f:
        fields = f.read().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')


def process_pid(pattern):
    out = subprocess.run(['pgrep', '-f', pattern], capture_output=True, text=True).stdout.split()
    out = [p for p in out if int(p) != os.getpid()]
    return int(out[0]) if out else None


class Scorer(Node):

    def __init__(self, args):
        super().__init__('baseline_scorer', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.args = args
        self.people = [args.target] + ([args.other] if args.other else [])
        self.gz = GazeboPoses(args.world, [args.robot] + self.people)
        self.rows = []
        self.last_msg = None        # sim time of the last /person/target
        self.loss_start = None
        self.losses = []            # durations of finished losses
        self.who_seq = []           # who each target message was
        self.current_who = None
        self.wrong_switches = 0
        self.start = None
        self.lap_done_at = None
        self.uncertainty = None
        self.create_subscription(PointStamped, args.target_topic, self.on_target, 10)
        if args.uncertainty_topic:
            self.create_subscription(Float64, args.uncertainty_topic,
                                     lambda m: setattr(self, 'uncertainty', m.data), 10)
        self.create_timer(0.1, self.sample)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_target(self, msg):
        if self.args.uncertainty_topic and (self.uncertainty is None
                                            or self.uncertainty > self.args.max_uncertainty):
            return      # the follower ignores this estimate: no usable target
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.loss_start is not None:
            self.losses.append(t - self.loss_start)
            self.loss_start = None
        self.last_msg = t
        best, best_d = 'neither', self.args.match_radius
        for name in self.people:
            truth = self.gz.in_robot_frame(self.args.robot, name, t)
            if truth is not None:
                d = math.dist((msg.point.x, msg.point.y), truth)
                if d < best_d:
                    best, best_d = name, d
        if best == self.args.other and self.current_who != self.args.other:
            self.wrong_switches += 1
        self.current_who = best
        self.who_seq.append(best)

    def sample(self):
        t = self.now()
        if t <= 0:
            return
        if self.start is None:
            self.start = t
        robot, target = self.gz.at(self.args.robot), self.gz.at(self.args.target)
        if robot is None or target is None:
            return
        tracking = self.last_msg is not None and t - self.last_msg <= self.args.loss_gap
        if not tracking and self.loss_start is None and self.last_msg is not None:
            self.loss_start = self.last_msg
        other = self.gz.at(self.args.other) if self.args.other else None
        self.rows.append({
            't': round(t - self.start, 2),
            'robot_x': round(robot[0], 3), 'robot_y': round(robot[1], 3),
            'target_x': round(target[0], 3), 'target_y': round(target[1], 3),
            'other_x': round(other[0], 3) if other else '',
            'other_y': round(other[1], 3) if other else '',
            'dist_m': round(math.dist(robot[:2], target[:2]), 3),
            'tracking': int(tracking),
            'following': self.current_who if tracking else 'none',
        })

    def lap_finished(self):
        try:
            with open(self.args.walk_log, errors='replace') as f:
                return 'Last waypoint reached' in f.read()
        except OSError:
            return False


def detector_stats(log_path, offset):
    """Mean ms/frame and frames/s from person_detector's log lines after `offset` bytes."""
    try:
        with open(log_path, errors='replace') as f:
            f.seek(offset)
            text = f.read()
    except OSError:
        return float('nan'), float('nan')
    hits = re.findall(r'\[person_detector\][^\n]*?([\d.]+) frames/s, ([\d.]+) ms per frame', text)
    if not hits:
        return float('nan'), float('nan')
    fps = [float(a) for a, _ in hits]
    ms = [float(b) for _, b in hits]
    return sum(ms) / len(ms), sum(fps) / len(fps)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--condition', required=True)
    p.add_argument('--run', type=int, required=True)
    p.add_argument('--start-name', default='')
    p.add_argument('--world', default='turtlebot4_house')
    p.add_argument('--robot', default='tiago')
    p.add_argument('--target', default='human')
    p.add_argument('--other', default='')
    p.add_argument('--walk-log', required=True, help="human_waypoints' log (lap end)")
    p.add_argument('--follow-log', required=True, help="camera follower's log (detector)")
    p.add_argument('--csv', required=True)
    p.add_argument('--summary', required=True)
    p.add_argument('--bag', default='')
    p.add_argument('--target-topic', default='/person/target')
    p.add_argument('--uncertainty-topic', default='',
                   help='UWB: /uwb/person_uncertainty (estimates above --max-uncertainty '
                        'do not count)')
    p.add_argument('--max-uncertainty', type=float, default=0.4, help='m')
    p.add_argument('--cost-process', default='people_follower/person_detector',
                   help='pgrep -f pattern of the perception node whose CPU use is measured')
    p.add_argument('--loss-gap', type=float, default=0.5)
    p.add_argument('--match-radius', type=float, default=1.0)
    p.add_argument('--success-dist', type=float, default=2.5)
    p.add_argument('--settle', type=float, default=8.0, help='s after the lap ends')
    p.add_argument('--timeout', type=float, default=480.0, help='sim s')
    p.add_argument('--wall-timeout', type=float, default=1200.0)
    args = p.parse_args()

    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    rclpy.init()
    node = Scorer(args)
    det_pid = process_pid(args.cost_process)
    cpu0 = proc_cpu_seconds(det_pid) if det_pid else None
    wall0 = time.monotonic()
    log_offset = os.path.getsize(args.follow_log) if os.path.exists(args.follow_log) else 0
    try:
        while time.monotonic() - wall0 < args.wall_timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.start is not None and node.now() - node.start > args.timeout:
                break
            if node.lap_done_at is None and node.lap_finished():
                node.lap_done_at = node.now()
            if node.lap_done_at is not None and node.now() - node.lap_done_at > args.settle:
                break
    except KeyboardInterrupt:
        pass
    wall = time.monotonic() - wall0
    cpu_pct = float('nan')
    if det_pid:
        try:
            cpu_pct = 100.0 * (proc_cpu_seconds(det_pid) - cpu0) / wall
        except OSError:
            pass
    ms, fps = detector_stats(args.follow_log, log_offset)

    rows = node.rows
    duration = rows[-1]['t'] if rows else 0.0
    unrecovered = int(node.loss_start is not None)
    loss_count = len(node.losses) + unrecovered
    dists = [r['dist_m'] for r in rows]
    mean = sum(dists) / len(dists) if dists else float('nan')
    std = math.sqrt(sum((d - mean) ** 2 for d in dists) / (len(dists) - 1)) if len(dists) > 1 \
        else float('nan')
    end = rows[-1] if rows else None
    lap = int(node.lap_done_at is not None)
    end_following = end['following'] if end else 'none'
    success = int(lap and end is not None and end['dist_m'] <= args.success_dist
                  and end_following == args.target)
    seq = node.who_seq
    summary = {
        'condition': args.condition, 'run': args.run, 'start': args.start_name,
        'duration_s': round(duration, 1), 'lap_finished': lap,
        'losses': loss_count,
        'losses_per_min': round(loss_count / (duration / 60), 3) if duration else '',
        'reacquire_mean_s': round(sum(node.losses) / len(node.losses), 2) if node.losses else '',
        'reacquire_max_s': round(max(node.losses), 2) if node.losses else '',
        'unrecovered': unrecovered,
        'dist_mean_m': round(mean, 3), 'dist_std_m': round(std, 3),
        'tracking_pct': round(100 * sum(r['tracking'] for r in rows) / len(rows), 1) if rows else '',
        'wrong_switches': node.wrong_switches,
        'on_other_pct': round(100 * seq.count(args.other) / len(seq), 1)
        if seq and args.other else 0.0,
        'end_dist_m': round(end['dist_m'], 2) if end else '',
        'end_following': end_following, 'success': success,
        'det_ms_per_frame': round(ms, 1), 'det_fps': round(fps, 1),
        'det_cpu_pct': round(cpu_pct, 1), 'bag': args.bag,
    }

    os.makedirs(os.path.dirname(os.path.abspath(args.csv)), exist_ok=True)
    with open(args.csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ['t'])
        w.writeheader()
        w.writerows(rows)
    new = not os.path.exists(args.summary)
    with open(args.summary, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        if new:
            w.writeheader()
        w.writerow(summary)
    for k, v in summary.items():
        print(f'{k}: {v}')
    node.gz.stop()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
