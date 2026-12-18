"""Nav2's keepout mask, plus a no-go circle round the person.

Publishes /keepout_filter_mask, the mask Nav2's KeepoutFilter reads in both costmaps
(tiago.launch.py points it there with costmap_filter_info_server). The mask is the map's
static keepout mask (maps/<map>_keepout.yaml: what the base lidar can't see, such as table
tops), if there is one, with the person's personal space added where UWB or the camera
puts them (person_topics: /uwb/person_odom and /person/target_odom, whichever spoke last;
a demo runs one or the other):

  - A no-go core. No part of the robot comes within person_space_m of the person's
    centre, so its centre stays person_space_m + robot_radius away (lethal). Without it,
    Nav2 sees the person only as the legs its lidar finds, with the same 0.3 m margin as
    furniture, and squeezed past them by the couch with 2 cm to spare.
  - A comfort ring comfort_m wide round the core, with a cost that fades to nothing.
    Nav2 leaves more room when it has it, and MPPI gets a slope to work with: a lethal
    edge with no slope round it stalled MPPI by the couch.

The circle is left out while the UWB estimate is stale or unsure (uncertainty above
max_uncertainty_m). Through walls the estimate can be metres off, and a circle in the
wrong place could close a doorway. The core also shrinks so that it never covers the robot
itself (robot_gap_m outside it), because Nav2 can't start from a lethal cell. The mask is
republished only when the circle changes by update_m or more: each new mask makes both
costmaps reload it.

Only Nav2 reads the mask (errands, and errand_runner's choice of where to stop). UWB
following doesn't use Nav2, so it can still come close.
"""

import math
import time

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64
import tf2_ros

from people_follower.places import load_map_grid


def person_mask(static, res, ox, oy, centre=None, core=0.0, ring=0.0, ring_cost=60):
    """Mask values (int8, row 0 at the lowest y): 100 on the static mask (a bool grid) and
    within core of centre; in the ring beyond the core, a cost falling linearly from
    ring_cost to 0; 0 elsewhere. Without a centre, just the static mask."""
    data = np.where(static, 100, 0).astype(np.int16)
    if centre is None:
        return data.astype(np.int8)
    rows, cols = static.shape
    xs = ox + (np.arange(cols) + 0.5) * res
    ys = oy + (np.arange(rows) + 0.5) * res
    d = np.hypot(xs[None, :] - centre[0], ys[:, None] - centre[1])
    cost = np.zeros(d.shape)
    if ring > 0:
        in_ring = (d > core) & (d < core + ring)
        cost[in_ring] = ring_cost * (1.0 - (d[in_ring] - core) / ring)
    cost[d <= core] = 100
    # Where the static mask and the circle overlap, the higher value wins
    return np.maximum(data, np.ceil(cost).astype(np.int16)).astype(np.int8)


def core_radius(person, robot, wanted, gap, minimum=0.3):
    """The no-go core's radius: wanted, shrunk so the robot's centre stays gap outside it.
    0 (no core) if that would leave less than minimum; wanted if the robot's position is
    unknown."""
    if robot is None:
        return wanted
    r = min(wanted, math.dist(person, robot) - gap)
    return r if r >= minimum else 0.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PersonKeepout(Node):
    """Publishes the static keepout mask with the person's no-go circle added."""

    def __init__(self):
        super().__init__('person_keepout')
        p = self.declare_parameter
        p('mask_yaml', '')            # static keepout mask (maps/<map>_keepout.yaml)
        p('map_yaml', '')             # without a mask: the map, for the mask's size (all free)
        p('person_space_m', 0.5)      # no part of the robot this close to the person's centre
        p('robot_radius', 0.3)        # as Nav2's costmaps (config/tiago/nav2_overrides.yaml)
        p('comfort_m', 0.5)           # width of the fading cost ring round the core
        p('comfort_cost', 60)         # the ring's cost next to the core (mask scale, 0-99)
        p('max_uncertainty_m', 0.4)   # as errand_runner's handover: steadier estimates only
        p('max_age_s', 2.0)           # older person estimates are dropped
        p('robot_gap_m', 0.1)         # the core stays this far short of the robot's centre
        p('update_m', 0.1)            # republish when the circle changes by this much
        p('base_frame', 'base_footprint')
        p('person_topics', ['/uwb/person_odom', '/person/target_odom'])
        get = lambda name: self.get_parameter(name).value  # noqa: E731
        self.core_m = get('person_space_m') + get('robot_radius')
        self.ring_m = get('comfort_m')
        self.ring_cost = int(get('comfort_cost'))
        self.max_uncertainty = get('max_uncertainty_m')
        self.max_age = get('max_age_s')
        self.gap = get('robot_gap_m')
        self.update_m = get('update_m')
        self.base_frame = get('base_frame')

        mask_yaml, map_yaml = get('mask_yaml'), get('map_yaml')
        if mask_yaml:
            self.static, self.res, self.ox, self.oy = load_map_grid(mask_yaml)
        elif map_yaml:
            grid, self.res, self.ox, self.oy = load_map_grid(map_yaml)
            self.static = np.zeros_like(grid)
        else:
            raise RuntimeError('person_keepout needs mask_yaml or map_yaml')

        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.person = None            # (PointStamped, monotonic time received)
        self.uncertainty = None       # (m, monotonic time received)
        for topic in get('person_topics'):
            self.create_subscription(PointStamped, topic, self.on_person, 10)
        self.create_subscription(Float64, '/uwb/person_uncertainty', self.on_uncertainty, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, '/keepout_filter_mask', latched)
        self.shown = None             # (centre, core) last published; centre None = no circle
        self.publish(None, 0.0)
        self.create_timer(0.5, self.update)
        self.get_logger().info(
            f'Keepout mask from {mask_yaml or map_yaml}, plus a no-go circle of '
            f'{self.core_m:.2f} m (robot centre) round the person')

    def on_person(self, msg):
        self.person = (msg, time.monotonic())

    def on_uncertainty(self, msg):
        self.uncertainty = (msg.data, time.monotonic())

    def lookup_xy(self, frame, x=0.0, y=0.0):
        """(x, y) in frame, on the map; None without a transform."""
        try:
            t = self.tf.lookup_transform('map', frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        c, s = math.cos(yaw_of(t.transform.rotation)), math.sin(yaw_of(t.transform.rotation))
        return (t.transform.translation.x + c * x - s * y,
                t.transform.translation.y + s * x + c * y)

    def person_xy(self):
        """The person on the map, or None while the estimate is stale or unsure."""
        if self.person is None or time.monotonic() - self.person[1] > self.max_age:
            return None
        # No uncertainty published: trust every estimate, as errand_runner does
        if self.uncertainty is not None and self.uncertainty[0] > self.max_uncertainty:
            return None
        msg = self.person[0]
        return self.lookup_xy(msg.header.frame_id, msg.point.x, msg.point.y)

    def update(self):
        person = self.person_xy()
        core = core_radius(person, self.lookup_xy(self.base_frame), self.core_m, self.gap) \
            if person else 0.0
        if self.shown is not None:
            centre, shown_core = self.shown
            if person is None and centre is None:
                return
            if (person is not None and centre is not None
                    and math.dist(person, centre) < self.update_m
                    and abs(core - shown_core) < self.update_m):
                return
            # Log the circle coming and going only: it moves with the person all the time
            if (person is None) != (centre is None):
                self.get_logger().info(
                    f'No-go circle round the person at ({person[0]:.2f}, {person[1]:.2f}), '
                    f'core {core:.2f} m' if person else
                    'No-go circle off: no steady UWB estimate of the person')
        self.publish(person, core)

    def publish(self, centre, core):
        data = person_mask(self.static, self.res, self.ox, self.oy, centre, core,
                           self.ring_m if centre else 0.0, self.ring_cost)
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.res
        m.info.height, m.info.width = data.shape
        m.info.origin.position.x, m.info.origin.position.y = self.ox, self.oy
        m.info.origin.orientation.w = 1.0
        m.data = data.flatten().tolist()
        self.pub.publish(m)
        self.shown = (centre, core)


def main():
    rclpy.init()
    node = PersonKeepout()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
