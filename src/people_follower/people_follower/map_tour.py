"""Drive the robot slowly round a house for SLAM, without Nav2 (scripts/map_house.sh runs it).

Why not Nav2 exploration (scripts/auto_map.sh): mapping turtlebot4_house that way with
TIAGo gave rooms rotated against each other. Nav2 was starved under the load (planner at
1-2 Hz) and ran its fast recovery spins, and a fast turn while SLAM is mapping can lay a
room down twice at different angles. Driving slowly along known routes instead gave a
map whose walls lie on the world's walls (docs/slam_before_after.png).

The tour:
    - visits every place in config/places_<world>.yaml, rooms and objects, nearest first
      (by route length), because every spot an errand can go to must be on the map;
    - drives the places roadmap's legs, which keep `clearance` from the world's furniture
      and go through the doorways (people_follower/places.py);
    - turns in place (at most max_turn) to face each leg, pauses so SLAM gets a still
      scan, then drives straight (at most max_speed);
    - makes a slow full turn at each place, and ends back where it started, so SLAM can
      close the loop.
The robot must start at the world origin facing +x: SLAM's map frame is where it starts,
and places are in world coordinates. Pose: TF odom -> base_frame.

Safety: it stops while anything is within stop_distance of the lidar, ahead (+-30 deg).
If a waypoint stays blocked for block_timeout_s, it skips it: Gazebo's lidar sees the
drawn shapes, which can be bigger than the collision boxes the roadmap keeps clear of.

Exit code: 0 every place visited, 2 some place skipped or unreachable (the map may have
gaps), 1 stopped early.
"""

import math
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import tf2_ros

from people_follower.places import load_static_boxes, Places, RoadMap

START = '_start'   # the roadmap point for where the tour starts and ends


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def tour_order(roadmap, start, names):
    """The order to visit names in: from start, always the nearest unvisited place by
    route length. Returns ([(name, route)], [names that can't be reached])."""
    here, left, order = start, list(names), []
    while left:
        best = None
        for name in left:
            route = roadmap.route(here, name)
            if route is not None:
                length = path_length([here] + route)
                if best is None or length < best[0]:
                    best = (length, name, route)
        if best is None:
            return order, left
        _, name, route = best
        order.append((name, route))
        left.remove(name)
        here = roadmap.points[name]
    return order, []


class MapTour(Node):

    def __init__(self):
        super().__init__('map_tour')
        self.declare_parameter('world', 'turtlebot4_house')
        self.declare_parameter('places_file', '')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_speed', 0.2)        # m/s
        self.declare_parameter('max_turn', 0.3)         # rad/s
        self.declare_parameter('clearance', 0.45)       # m from furniture for every leg
        self.declare_parameter('stop_distance', 0.2)    # m from the lidar
        self.declare_parameter('block_timeout_s', 5.0)
        self.declare_parameter('turn_pause_s', 1.0)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        share = get_package_share_directory('people_follower')
        world = p('world')
        self.places = Places.from_file(
            p('places_file') or os.path.join(share, 'config', f'places_{world}.yaml'))
        self.boxes = load_static_boxes(os.path.join(share, 'worlds', f'{world}.sdf'))
        self.base_frame = p('base_frame')
        self.max_speed, self.max_turn = p('max_speed'), p('max_turn')
        self.clearance, self.stop_distance = p('clearance'), p('stop_distance')
        self.block_timeout_s, self.turn_pause_s = p('block_timeout_s'), p('turn_pause_s')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)

    def on_scan(self, msg):
        self.scan = msg

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.05)

    def pose(self):
        """(x, y, yaw) in odom; waits for TF."""
        while True:
            try:
                t = self.tf.lookup_transform('odom', self.base_frame, rclpy.time.Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return t.transform.translation.x, t.transform.translation.y, yaw
            except tf2_ros.TransformException:
                self.tick()

    def send(self, v, w):
        msg = TwistStamped()
        # Stamped with the sim clock: the base controller drops commands older than 0.5 s
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def blocked(self):
        s = self.scan
        if s is None:
            return False
        return any(abs(wrap(s.angle_min + i * s.angle_increment)) < math.radians(30)
                   and s.range_min < r < self.stop_distance
                   for i, r in enumerate(s.ranges))

    def pause(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(0, 0)
            self.tick()

    def turn_to(self, heading):
        while True:
            self.tick()
            err = wrap(heading - self.pose()[2])
            if abs(err) < math.radians(2):
                break
            w = max(-self.max_turn, min(self.max_turn, 1.5 * err))
            # A floor on the speed so the last few degrees don't take forever
            self.send(0, math.copysign(max(abs(w), 0.08), w))
        self.pause(self.turn_pause_s)   # SLAM gets a still scan after every turn

    def go_to(self, gx, gy):
        """Drive to (gx, gy). False if it stayed blocked and was skipped."""
        x, y, _ = self.pose()
        if math.dist((x, y), (gx, gy)) < 0.08:
            return True
        self.turn_to(math.atan2(gy - y, gx - x))
        blocked_since = None
        while True:
            self.tick()
            x, y, th = self.pose()
            d = math.dist((x, y), (gx, gy))
            if d < 0.08:
                break
            err = wrap(math.atan2(gy - y, gx - x) - th)
            if abs(err) > math.radians(25):
                self.turn_to(math.atan2(gy - y, gx - x))
                continue
            if self.blocked():
                self.send(0, 0)
                if blocked_since is None:
                    blocked_since = time.monotonic()
                    self.get_logger().info(
                        f'Something within {self.stop_distance} m of the lidar at '
                        f'({x:.2f}, {y:.2f}); waiting')
                elif time.monotonic() - blocked_since > self.block_timeout_s:
                    self.get_logger().warning(
                        f'Still blocked {d:.2f} m short of ({gx:.2f}, {gy:.2f}): skipping it')
                    return False
                continue
            blocked_since = None
            self.send(min(self.max_speed, 0.5 * d + 0.05),
                      max(-self.max_turn, min(self.max_turn, 1.2 * err)))
        self.pause(0.5)
        return True

    def full_turn(self):
        heading = self.pose()[2]
        for k in range(1, 5):
            self.turn_to(heading + k * math.pi / 2)

    def drive(self, route):
        """Drive a route; returns how many of its waypoints were skipped."""
        return sum(not self.go_to(x, y) for x, y in route)

    def run(self):
        """The whole tour. Returns the exit code."""
        start = self.pose()[:2]
        if math.dist(start, (0.0, 0.0)) > 0.3:
            self.get_logger().warning(
                f'Starting at ({start[0]:.2f}, {start[1]:.2f}), not the world origin: the '
                f"map's frame won't be the world's, so the places won't line up with it")
        points = self.places.route_points()
        points[START] = start
        roadmap = RoadMap(points, self.boxes, self.clearance)
        order, unreachable = tour_order(roadmap, start, self.places.names())
        for name in unreachable:
            self.get_logger().warning(f'No route to {name}: it will not be on the map')
        self.get_logger().info(
            f'Tour of {len(order)} places: ' + ', '.join(name for name, _ in order))
        began, skipped = time.monotonic(), 0
        self.pause(2.0)
        for name, route in order:
            skipped += self.drive(route)
            self.full_turn()
            x, y, _ = self.pose()
            self.get_logger().info(f'Mapped round {name} from ({x:.2f}, {y:.2f}) after '
                                   f'{time.monotonic() - began:.0f} s')
        route = roadmap.route(self.pose()[:2], START)
        skipped += self.drive(route or [])
        self.full_turn()
        self.pause(2.0)
        self.get_logger().info(
            f'Tour done after {time.monotonic() - began:.0f} s; {skipped} waypoint(s) skipped')
        return 2 if skipped or unreachable else 0


def main():
    rclpy.init()
    node = MapTour()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send(0, 0)   # never leave the robot driving
            node.destroy_node()
            rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
