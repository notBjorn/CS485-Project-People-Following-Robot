"""Run errands: drive the robot to named places (rooms and objects) with Nav2, then
optionally back to the person, and hand over to following (UWB or camera).

Places come from config/places_<world>.yaml (people_follower/places.py): rooms such as
kitchen or bedroom, and objects such as pill_bottle, by name or alias ("pills"). The
robot drives to the place's spot with Nav2's navigate_to_pose and stops facing the
place's direction (for an object: facing the object). Places are in the world frame,
which is the map frame (the map is drawn from the world file: scripts/world_to_map.py).
Needs localization + Nav2 on the world's map: ./scripts/launch_errands.sh runs it all,
and ./scripts/demo_errand.sh adds UWB following and the person.

Ask for an errand with either:
    ~/go_to_place    people_follower_interfaces/action/GoToPlace   (./scripts/go_to.sh kitchen)
    /errand/request  std_msgs/String, a place: the person asking (their routine's "ask"
                     steps). These errands always come back to the person.
A new errand replaces the current one. Progress is logged and published on
/errand/status (std_msgs/String).

An errand:
    1. Pauses UWB following (/uwb_follower/enable false), if the follower is running, so
       only Nav2 drives.
    2. Drives to the place, then stays stay_s there.
    3. With return_to_person (or when the person asked): drives back to the person, using
       their UWB position (/uwb/person_odom, put on the map with TF). It aims for a spot
       approach_m from them that is free on the map, off the keepout mask
       (/keepout_filter_mask, if served) and in plain view of them (so in
       their room, not behind a wall), the free spot nearest the robot. From far away
       and through walls the estimate jumps metres while the person stands still, so it
       re-aims only when the estimate shifts more than retarget_m and more than twice
       its uncertainty (/uwb/person_uncertainty); the estimate gets better as the robot
       gets closer. An estimate off the floor (in a wall, or outside the house: ranges
       through walls come back long) is moved to the nearest floor first. If Nav2 gets
       there and the person isn't close, or Nav2 can't get there, it aims again with the
       latest estimate, up to 3 Nav2 goals; then the follower takes over if the robot got
       there, and the errand fails if Nav2 never could.
       With the camera instead of UWB (search true), the robot can't know where the
       person went while it was away, so it looks for them first (see Searching, below),
       then comes back to them as above, with the camera's position of them.
    4. Hands over once within handover_m of the person, with nothing on the map between
       them and an estimate no more uncertain than handover_uncertainty_m: stops Nav2, clears the follower's old trail (/uwb_follower/clear_trail) and
       turns following back on. If the errand fails or is cancelled, following is turned
       back on too (trail cleared), so a failure never leaves the robot switched off.
       Without return_to_person, a successful errand leaves following paused on purpose:
       the robot stays at the place until the next errand with return_to_person.

Searching (search true: following by camera, camera_follow.launch.py):
    The camera only sees what is in front of it. When the errand is done, errand_runner
    asks person_tracker to forget its target (~/reset_target), so the first person the
    camera sees becomes the one to follow. Then it looks for them:
      1. where they were when the errand began (a free spot near there, facing it),
      2. then each room, nearest to that spot first (the room's place in the places file).
    It turns once round on the spot at each (Nav2's spin behaviour), and stops as soon as
    the camera has someone, while driving or turning. If no room turns them up, the errand
    fails and following is turned back on: the follower turns on the spot looking for them.

Parameters:
    world             places file config/places_<world>.yaml from this package (turtlebot4_house)
    places_file       a places file path instead (overrides world)
    nav2_wait_s       how long an errand waits for Nav2's navigate_to_pose server (30 s)
    follower          the UWB follower node's name, for its services (uwb_follower)
    approach_m        how far from the person to aim for when coming back (1.0 m)
    clearance_m       how much free map round a spot to aim for (0.45 m: TIAGo's 0.3 m + margin)
    handover_m        hand over to following within this distance of the person (1.5 m)
    retarget_m        re-aim when the person has moved this far (0.8 m), and more than
                      twice the estimate's uncertainty
    handover_uncertainty_m  hand over only on an estimate this certain (0.4 m: the
                      follower's own max_uncertainty_m, so it trusts what it is handed)
    person_timeout_s  give up coming back with no UWB estimate for this long (15 s)
    base_frame        the robot's base frame on the map (base_footprint)
    person_topic      the person's position (/uwb/person_odom; the camera's is
                      /person/target_odom)
    uncertainty_topic its uncertainty (/uwb/person_uncertainty; '' for none: the camera)
    search            look for the person after an errand (false; true for the camera)
    tracker           person_tracker's node name, for ~/reset_target (person_tracker)
"""

import math
import os
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped
from builtin_interfaces.msg import Duration
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool, Trigger
import tf2_ros

from people_follower.places import Places
from people_follower_interfaces.action import GoToPlace

POLL_S = 0.05        # how often an errand checks on Nav2, cancels and replacements
RETARGET_EVERY_S = 1.0
APPROACH_DIRECTIONS = 16
APPROACH_ATTEMPTS = 3   # Nav2 goals towards the person before leaving it to the follower


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Stop(Exception):
    """The errand must end now: cancelled, or replaced by a newer errand."""


class ErrandRunner(Node):

    def __init__(self):
        super().__init__('errand_runner')
        self.declare_parameter('world', 'turtlebot4_house')
        self.declare_parameter('places_file', '')
        self.declare_parameter('nav2_wait_s', 30.0)
        self.declare_parameter('follower', 'uwb_follower')
        self.declare_parameter('approach_m', 1.0)
        self.declare_parameter('clearance_m', 0.45)
        self.declare_parameter('handover_m', 1.5)
        self.declare_parameter('retarget_m', 0.8)
        self.declare_parameter('person_timeout_s', 15.0)
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('handover_uncertainty_m', 0.4)
        self.declare_parameter('person_topic', '/uwb/person_odom')
        self.declare_parameter('uncertainty_topic', '/uwb/person_uncertainty')
        self.declare_parameter('search', False)
        self.declare_parameter('tracker', 'person_tracker')
        path =self.get_parameter('places_file').value or os.path.join(
            get_package_share_directory('people_follower'), 'config',
            f"places_{self.get_parameter('world').value}.yaml")
        self.places = Places.from_file(path)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.nav2_wait_s = p('nav2_wait_s')
        self.approach_m, self.clearance_m = p('approach_m'), p('clearance_m')
        self.handover_m, self.retarget_m = p('handover_m'), p('retarget_m')
        self.person_timeout_s = p('person_timeout_s')
        self.base_frame = p('base_frame')
        self.handover_uncertainty_m = p('handover_uncertainty_m')
        self.search = p('search')
        self.last_seen = None     # (x, y) on the map: where the person was as the errand began

        # Reentrant + a multi-threaded executor: an errand's execute callback waits on
        # Nav2 while other callbacks (Nav2's replies, UWB, new requests) keep running
        group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        follower = p('follower')
        self.follow_enable = self.create_client(SetBool, f'/{follower}/enable',
                                                callback_group=group)
        self.follow_clear = self.create_client(Trigger, f'/{follower}/clear_trail',
                                               callback_group=group)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        self.person = None        # (PointStamped in odom, monotonic time received)
        self.create_subscription(PointStamped, p('person_topic'), self.on_person, 10,
                                 callback_group=group)
        self.uncertainty = None   # (m, monotonic time received): /uwb/person_uncertainty
        if p('uncertainty_topic'):
            self.create_subscription(Float64, p('uncertainty_topic'), self.on_uncertainty, 10,
                                     callback_group=group)
        # Searching (camera): Nav2's spin to look round, and the tracker's target reset
        self.spin = ActionClient(self, Spin, 'spin', callback_group=group)
        self.tracker_reset = self.create_client(Trigger, f"/{p('tracker')}/reset_target",
                                                callback_group=group)
        self.map = None           # (occupied bool grid, resolution, origin x, origin y)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched,
                                 callback_group=group)
        # Nav2's keepout mask, if the launch serves one (tiago.launch.py, person_keepout):
        # where the robot's centre may not go because of things the lidar can't see (table
        # tops), and round the person
        self.mask = None          # (keepout bool grid, resolution, origin x, origin y)
        self.create_subscription(OccupancyGrid, '/keepout_filter_mask', self.on_mask, latched,
                                 callback_group=group)

        self.lock = threading.Lock()
        self.current = None   # the errand's goal handle being run; older ones stop
        self.server = ActionServer(
            self, GoToPlace, '~/go_to_place', execute_callback=self.execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            handle_accepted_callback=self.on_accepted,
            cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
            callback_group=group)
        # /errand/request goes through our own action server, so it is handled (and
        # replaced) exactly like a go_to.sh goal
        self.self_client = ActionClient(self, GoToPlace, '~/go_to_place', callback_group=group)
        self.status_pub = self.create_publisher(String, '/errand/status', 10)
        self.create_subscription(String, '/errand/request', self.on_request, 10,
                                 callback_group=group)
        self.get_logger().info(f'Errands in {self.places.world}: {", ".join(self.places.names())}')

    # --- Inputs ---------------------------------------------------------------------------

    def status(self, text, warn=False):
        # Two separate calls: rclpy remembers each logging call site's severity and raises
        # if one call site logs at two different severities
        if warn:
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def on_person(self, msg):
        self.person = (msg, time.monotonic())

    def on_uncertainty(self, msg):
        self.uncertainty = (msg.data, time.monotonic())

    def person_spread(self):
        """How far off the person's UWB estimate may be (m), from uwb_localizer. 0 if it
        doesn't publish its uncertainty, so every estimate is trusted (as uwb_follower does)."""
        if self.uncertainty is None:
            return 0.0
        value, received = self.uncertainty
        # Stale: the localizer stopped publishing it; don't trust what it last said
        return value if time.monotonic() - received <= 2.0 else math.inf

    def on_map(self, msg):
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        # Unknown counts as blocked: a spot to stop at must be known free floor
        self.map = (grid != 0, msg.info.resolution,
                    msg.info.origin.position.x, msg.info.origin.position.y)

    def on_mask(self, msg):
        grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        # Lethal cells only: the person's comfort ring (person_keepout) has lower costs, and
        # the spot it comes back to is inside that ring, by design
        self.mask = (grid >= 100, msg.info.resolution,
                     msg.info.origin.position.x, msg.info.origin.position.y)

    def kept_out(self, x, y):
        """Whether (x, y) is on the keepout mask (False without a mask, or off it)."""
        if self.mask is None:
            return False
        keepout, res, ox, oy = self.mask
        r, c = int((y - oy) / res), int((x - ox) / res)
        return 0 <= r < keepout.shape[0] and 0 <= c < keepout.shape[1] and bool(keepout[r, c])

    def on_request(self, msg):
        self.status(f"the person asked for an errand: '{msg.data}'")
        self.self_client.send_goal_async(GoToPlace.Goal(place=msg.data, return_to_person=True))

    def on_accepted(self, goal_handle):
        with self.lock:
            self.current = goal_handle   # the running errand sees this and stops
        goal_handle.execute()

    # --- Helpers --------------------------------------------------------------------------

    def check(self, goal_handle):
        """Raise Stop if the errand was cancelled or replaced."""
        if goal_handle.is_cancel_requested:
            raise Stop('cancelled')
        if goal_handle is not self.current:
            raise Stop('replaced by a newer errand')

    def call(self, client, request, timeout=5.0):
        """Call a service if it exists; returns the response, or None."""
        if not client.wait_for_service(timeout_sec=0.5):
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(POLL_S)
        return future.result() if future.done() else None

    def set_following(self, on):
        """Turn UWB following on or off. False if the follower isn't running."""
        return self.call(self.follow_enable, SetBool.Request(data=on)) is not None

    def resume_following(self):
        """Turn following back on from where the robot is now. False if not running."""
        # The follower's breadcrumbs were dropped before Nav2 drove the robot away, so
        # they lead somewhere stale: clear them first so it starts afresh from the person
        self.call(self.follow_clear, Trigger.Request())
        return self.set_following(True)

    def pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    def robot_xy(self):
        """The robot's (x, y) on the map from localization, or None."""
        try:
            t = self.tf.lookup_transform('map', self.base_frame, rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def person_xy(self, max_age_s=2.0):
        """The person's latest position on the map, or None if older than max_age_s (None:
        any age) or not on the map."""
        if self.person is None:
            return None
        msg, received = self.person
        if max_age_s is not None and time.monotonic() - received > max_age_s:
            return None
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id, rclpy.time.Time())
        except tf2_ros.TransformException:
            return None
        yaw = yaw_of(t.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = msg.point.x, msg.point.y
        return (t.transform.translation.x + c * x - s * y,
                t.transform.translation.y + s * x + c * y)

    def cell(self, x, y):
        _, res, ox, oy = self.map
        return int((y - oy) / res), int((x - ox) / res)

    def free_spot(self, x, y):
        """Whether the robot can stop at (x, y): free floor on the map within clearance_m,
        and off the keepout mask (which already allows for the robot's size)."""
        if self.kept_out(x, y):
            return False
        occupied, res, _, _ = self.map
        r, c = self.cell(x, y)
        k = int(math.ceil(self.clearance_m / res))
        if r - k < 0 or c - k < 0 or r + k >= occupied.shape[0] or c + k >= occupied.shape[1]:
            return False
        window = occupied[r - k:r + k + 1, c - k:c + k + 1]
        rows, cols = np.ogrid[-k:k + 1, -k:k + 1]
        return not window[(rows * rows + cols * cols) * res * res <= self.clearance_m ** 2].any()

    def in_view(self, a, b):
        """Whether the straight line a-b crosses no occupied map cell (beyond the ends)."""
        occupied, res, _, _ = self.map
        steps = max(1, int(math.dist(a, b) / (res / 2)))
        for i in range(steps + 1):
            t = i / steps
            r, c = self.cell(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            if not (0 <= r < occupied.shape[0] and 0 <= c < occupied.shape[1]):
                return False
            # The person themself isn't on the static map; anything else on the line is
            if occupied[r, c]:
                return False
        return True

    def on_floor(self, point, search_m=3.0):
        """The nearest free floor on the map to point: point itself if it is free floor,
        None if there is none within search_m (or no map yet). A person stands on the
        floor, but a UWB estimate can be inside a wall or outside the house: ranges
        through walls come back long, so a far estimate can be metres off."""
        if self.map is None:
            return None
        occupied, res, ox, oy = self.map
        r, c = self.cell(*point)
        if 0 <= r < occupied.shape[0] and 0 <= c < occupied.shape[1] and not occupied[r, c]:
            return point
        k = int(math.ceil(search_m / res))
        r0, c0 = max(r - k, 0), max(c - k, 0)
        rows, cols = np.nonzero(~occupied[r0:max(r + k + 1, 0), c0:max(c + k + 1, 0)])
        if rows.size == 0:
            return None
        xs, ys = ox + (cols + c0 + 0.5) * res, oy + (rows + r0 + 0.5) * res
        d = np.hypot(xs - point[0], ys - point[1])
        i = int(d.argmin())
        return (float(xs[i]), float(ys[i])) if d[i] <= search_m else None

    def approach_spot(self, person, robot):
        """Where to stop near the person: free, in view of them, nearest the robot."""
        if self.map is None:
            return None
        spots = []
        for i in range(APPROACH_DIRECTIONS):
            a = 2 * math.pi * i / APPROACH_DIRECTIONS
            spot = (person[0] + self.approach_m * math.cos(a),
                    person[1] + self.approach_m * math.sin(a))
            if self.free_spot(*spot) and self.in_view(spot, person):
                spots.append(spot)
        if not spots:
            return None
        return min(spots, key=lambda s: math.dist(s, robot) if robot else 0.0)

    # --- Driving --------------------------------------------------------------------------

    def drive(self, goal_handle, feedback, pose, until=None):
        """Drive to pose with Nav2. until() -> a new pose to re-aim at, True to stop early
        (done), or None to carry on; checked every RETARGET_EVERY_S.
        Returns 'arrived', 'stopped early' or a reason Nav2 failed. Raises Stop."""
        def on_nav_feedback(msg):
            feedback.distance_remaining = msg.feedback.distance_remaining
            goal_handle.publish_feedback(feedback)

        while True:
            sent = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose),
                                            feedback_callback=on_nav_feedback)
            while not sent.done():
                time.sleep(POLL_S)
            nav_goal = sent.result()
            if not nav_goal.accepted:
                return 'Nav2 refused the goal'
            done = nav_goal.get_result_async()
            next_check = time.monotonic() + RETARGET_EVERY_S
            new_pose = None
            try:
                while not done.done():
                    self.check(goal_handle)
                    if until is not None and time.monotonic() >= next_check:
                        next_check = time.monotonic() + RETARGET_EVERY_S
                        verdict = until()
                        if verdict is True:
                            nav_goal.cancel_goal_async()
                            return 'stopped early'
                        if verdict is not None:
                            new_pose = verdict
                            break
                    time.sleep(POLL_S)
            except Stop:
                nav_goal.cancel_goal_async()
                raise
            if new_pose is not None:
                pose = new_pose     # a new goal replaces the old one in Nav2
                continue
            self.check(goal_handle)
            nav_status = done.result().status
            if nav_status == GoalStatus.STATUS_SUCCEEDED:
                return 'arrived'
            return {GoalStatus.STATUS_ABORTED: 'Nav2 gave up (no path, or stuck)',
                    GoalStatus.STATUS_CANCELED: 'Nav2 cancelled the goal'}.get(
                        nav_status, f'Nav2 ended with status {nav_status}')

    # --- Searching (camera) ---------------------------------------------------------------

    def search_spots(self, last_seen, robot):
        """[(description, (x, y), yaw)] to look for the person from, in order: near where
        they were last seen, then each room's place, nearest to there first."""
        spots = []
        start_room = None
        if last_seen is not None:
            start_room = self.places.room_at(*last_seen)
            spot = self.approach_spot(last_seen, robot) or self.on_floor(last_seen)
            if spot is not None:
                yaw = math.atan2(last_seen[1] - spot[1], last_seen[0] - spot[0])
                spots.append((f'where they were last seen ({start_room or "no room"})',
                              spot, yaw))
        rooms = [self.places.places[name] for name in self.places.names()
                 if not self.places.places[name].is_object and name != start_room]
        ref = last_seen or robot or (0.0, 0.0)
        rooms.sort(key=lambda place: math.dist((place.x, place.y), ref))
        spots += [(f'the {place.name.replace("_", " ")}', (place.x, place.y),
                   math.radians(place.yaw_deg)) for place in rooms]
        return spots

    def look_around(self, goal_handle, seen):
        """Turn once round on the spot (Nav2's spin), stopping as soon as seen().
        Returns True if seen."""
        if not self.spin.wait_for_server(timeout_sec=2.0):
            self.status("Nav2's spin behaviour isn't running: can't look round", warn=True)
            return seen()
        sent = self.spin.send_goal_async(Spin.Goal(
            target_yaw=2.0 * math.pi, time_allowance=Duration(sec=40)))
        while not sent.done():
            time.sleep(POLL_S)
        spin_goal = sent.result()
        if not spin_goal.accepted:
            return seen()
        done = spin_goal.get_result_async()
        try:
            while not done.done():
                self.check(goal_handle)
                if seen():
                    spin_goal.cancel_goal_async()
                    return True
                time.sleep(POLL_S)
        except Stop:
            spin_goal.cancel_goal_async()
            raise
        return seen()

    def search_for_person(self, goal_handle, feedback):
        """Camera: find the person (see Searching in the module docstring). True once the
        camera has them."""
        # Forget the old target and any estimate of it: whoever the camera sees next is the
        # person, wherever they have gone
        if self.call(self.tracker_reset, Trigger.Request()) is None:
            self.status("person_tracker isn't running: can't look for the person", warn=True)
            return False
        self.person = None
        reset_at = time.monotonic() + 0.3   # anything sooner was sent before the reset

        def seen():
            return (self.person is not None and self.person[1] > reset_at
                    and self.person_xy() is not None)

        feedback.state, feedback.distance_remaining = 'searching', math.nan
        goal_handle.publish_feedback(feedback)
        spots = self.search_spots(self.last_seen, self.robot_xy())
        for i, (what, (x, y), yaw) in enumerate(spots, 1):
            self.check(goal_handle)
            if seen():
                return True
            self.status(f'looking for the person: {what} ({i} of {len(spots)})')
            outcome = self.drive(goal_handle, feedback, self.pose(x, y, yaw),
                                 until=lambda: True if seen() else None)
            if outcome == 'stopped early':
                return True
            if outcome != 'arrived':
                self.status(f"couldn't get to {what} ({outcome}); looking from here", warn=True)
            if self.look_around(goal_handle, seen):
                return True
        return False

    def go_back_to_person(self, goal_handle, feedback):
        """Drive to the person and hand over to the follower. Returns (success, message)."""
        if self.search:
            if not self.search_for_person(goal_handle, feedback):
                following = self.resume_following()
                return False, ("couldn't find the person in any room"
                               + ('; following again, which keeps looking' if following
                                  else ''))
            person = self.person_xy()
            if person is not None:
                self.status(f'found the person at ({person[0]:.2f}, {person[1]:.2f}) '
                            f'({self.places.room_at(*person) or "no room"})')
        feedback.state, feedback.distance_remaining = 'returning', math.nan
        goal_handle.publish_feedback(feedback)
        waited = time.monotonic()
        while True:
            self.check(goal_handle)
            person, robot = self.person_xy(), self.robot_xy()
            if person is not None and robot is not None:
                break
            if time.monotonic() - waited > self.person_timeout_s:
                return False, ('no estimate of the person (is uwb_localizer or '
                               'person_tracker running?) or no localization')
            time.sleep(0.2)

        def target(person, robot):
            """(person, spot, Nav2 pose at the spot facing the person) to aim for; the
            person's estimate moved onto the floor if it is off it."""
            floor = self.on_floor(person)
            if floor is not None and floor != person:
                self.status(f'the estimate ({person[0]:.2f}, {person[1]:.2f}) is off the '
                            f'floor: taking the nearest floor, ({floor[0]:.2f}, {floor[1]:.2f})')
            person = floor or person
            spot = self.approach_spot(person, robot)
            if spot is None:   # nowhere free in view: let Nav2 get as near as it can
                spot = person
            yaw = math.atan2(person[1] - spot[1], person[0] - spot[0])
            return person, spot, self.pose(spot[0], spot[1], yaw)

        person, spot, pose = target(person, robot)   # the estimate the wait above found
        aim = (person, spot)   # the person's position aimed for, and the spot near them

        def close_or_retarget():
            nonlocal aim
            person, robot = self.person_xy(), self.robot_xy()
            if person is None or robot is None:
                return None     # carry on to the last aim until the estimate is back
            spread = self.person_spread()
            # Hand over only on an estimate the follower will trust too: a noisy one can
            # land next to the robot while the person is behind a wall
            if (math.dist(person, robot) <= self.handover_m
                    and spread <= self.handover_uncertainty_m and self.in_view(robot, person)):
                return True
            # Through walls and from far away the estimate jumps metres while the person
            # stands still: re-aim only for a shift the noise can't explain
            if math.dist(self.on_floor(person) or person, aim[0]) > max(self.retarget_m,
                                                                         2.0 * spread):
                person, spot, pose = target(person, robot)
                aim = (person, spot)
                self.status(f'the person seems to have moved, to ({person[0]:.2f}, '
                            f'{person[1]:.2f}) (+-{spread:.1f} m): now heading for '
                            f'({spot[0]:.2f}, {spot[1]:.2f})')
                return pose
            return None

        room = self.places.room_at(*person) or 'no room'
        self.status(f'going back to the person, at ({person[0]:.2f}, {person[1]:.2f}) '
                    f'({room}, +-{self.person_spread():.1f} m): heading for '
                    f'({spot[0]:.2f}, {spot[1]:.2f})')
        for attempt in range(1, APPROACH_ATTEMPTS + 1):
            outcome = self.drive(goal_handle, feedback, pose, until=close_or_retarget)
            if outcome == 'stopped early':
                break           # close to the person, on a reliable estimate
            person, robot = self.person_xy(), self.robot_xy()
            if outcome != 'arrived':
                # Nav2 couldn't get there: most likely a bad far-off estimate. Try again
                # with the latest one, which gets better as the robot gets closer.
                if attempt == APPROACH_ATTEMPTS or person is None or robot is None:
                    return False, f"couldn't get back to the person: {outcome}"
                why = f"Nav2 couldn't get there ({outcome})"
            else:
                # Nav2 reached the spot, but the person isn't reliably close: they moved
                # less than a re-aim needs, or the estimate was off
                if person is None or robot is None:
                    break
                why = 'there, but the person is not close yet'
            person, spot, pose = target(person, robot)
            aim = (person, spot)
            self.status(f'{why}: heading for ({spot[0]:.2f}, {spot[1]:.2f}), near the person '
                        f'at ({person[0]:.2f}, {person[1]:.2f}) (+-{self.person_spread():.1f} m)')
        # Out of attempts, the follower takes it from here: it finds the person on its own
        following = self.resume_following()
        return True, ('back with the person; ' + ('following again' if following else
                      'uwb_follower is not running, so not following'))

    # --- The errand -----------------------------------------------------------------------

    def execute(self, goal_handle):
        start = time.monotonic()
        request = goal_handle.request
        result = GoToPlace.Result()
        feedback = GoToPlace.Feedback(state='navigating', distance_remaining=math.nan)
        paused = False

        def finish(success, message, canceled=False):
            result.success, result.message = success, message
            result.duration_s = time.monotonic() - start
            # Never leave following switched off: if this errand paused it and is ending
            # without having handed over, turn it back on. (A newer errand pauses it again.)
            if paused and not success and goal_handle is self.current:
                self.resume_following()
            self.status(message, warn=not success)
            if success:
                goal_handle.succeed()
            elif canceled:
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return result

        try:
            place = self.places.resolve(request.place)
        except KeyError as e:
            return finish(False, e.args[0])
        result.place = place.name
        if not self.nav.wait_for_server(timeout_sec=self.nav2_wait_s):
            return finish(False, f'not going to {place.name}: Nav2 (navigate_to_pose) '
                                 f'is not running. Start it with ./scripts/launch_errands.sh')
        try:
            # Where the person was last seen as the robot leaves, however long ago (the
            # camera may have lost them): where a camera search starts
            self.last_seen = self.person_xy(max_age_s=None) or self.robot_xy()
            paused = self.set_following(False)
            self.status(f'going to {place.name} ({place.room}) at '
                        f'({place.x:.2f}, {place.y:.2f}), facing {place.yaw_deg:g} deg'
                        + ('; following paused' if paused else ''))
            goal_handle.publish_feedback(feedback)
            outcome = self.drive(goal_handle, feedback,
                                 self.pose(place.x, place.y, math.radians(place.yaw_deg)))
            reached = outcome == 'arrived'
            took = time.monotonic() - start
            if reached:
                self.status(f'arrived at {place.name} after {took:.1f} s')
                if request.stay_s > 0:
                    feedback.state = 'at_place'
                    goal_handle.publish_feedback(feedback)
                    end = time.monotonic() + request.stay_s
                    while time.monotonic() < end:
                        self.check(goal_handle)
                        time.sleep(POLL_S)
            else:
                self.status(f"didn't reach {place.name}: {outcome}", warn=True)
            if not request.return_to_person:
                if reached:
                    return finish(True, f'arrived at {place.name} after {took:.1f} s')
                return finish(False, f"didn't reach {place.name}: {outcome}")
            # Come back to the person whether or not the place was reached: better than
            # being left alone with a robot stuck somewhere else
            back, message = self.go_back_to_person(goal_handle, feedback)
            if back:
                paused = False      # handed over; following is on again
            prefix = f'went to {place.name}' if reached else f"couldn't reach {place.name}"
            return finish(reached and back, f'{prefix}; {message}')
        except Stop as stop:
            return finish(False, f'errand to {place.name} {stop.args[0]}',
                          canceled=stop.args[0] == 'cancelled')


def main():
    rclpy.init()
    node = ErrandRunner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
