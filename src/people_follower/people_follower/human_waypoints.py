"""Walk a simulated person: through a list of waypoints, or between named places.

Reads the person's true pose from /model/human/odometry (Gazebo OdometryPublisher)
and steers it with geometry_msgs/Twist on /model/human/cmd_vel (Gazebo
VelocityControl): turn toward the next point, walk forward, repeat.
Run it with scripts/launch_human_waypoints.sh (waypoints) or scripts/launch_person.sh
(places), which also start the bridges.

Waypoint mode (places_file empty, as before): walk the flat waypoints list from the
parameter file (config/human_waypoints*.yaml), pausing at each, optionally looping.

Places mode (places_file set, e.g. config/places_turtlebot4_house.yaml): the person walks
to named places (kitchen, pill_bottle, ...), routed through the doorways along straight
legs that keep clearance from every wall and piece of furniture in the world file
(people_follower/places.py). What to do comes from:
    - a routine (routine parameter, from routines_file; see
      config/routines_turtlebot4_house.yaml): go to places and stay a while, wait, or ask
      the robot to go somewhere (an errand, published on /errand/request);
    - live commands, which stop the routine:
        ~/go_to    std_msgs/String  a place: walk there and stand (scripts/person_go_to.sh)
        ~/routine  std_msgs/String  start a routine by name; '' or 'stop' stands still
The person reports what it is doing on ~/status (std_msgs/String).
"""

import math
import os
import random
import signal

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
import yaml

from people_follower.places import load_static_boxes, Places, RoadMap


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def load_routines(path):
    """Routines from a routines file: name -> {'steps': [...], 'repeat': bool, 'shuffle': bool}."""
    with open(path) as f:
        routines = (yaml.safe_load(f) or {}).get('routines') or {}
    for name, routine in routines.items():
        for step in routine.get('steps') or []:
            if not isinstance(step, dict) or not ({'go', 'wait', 'ask'} & set(step)):
                raise ValueError(f"routine '{name}': each step needs go, wait or ask, got {step}")
    return routines


class HumanWaypoints(Node):

    def __init__(self):
        super().__init__('human_waypoints')
        # Flat [x1, y1, x2, y2, ...] because ROS parameters can't hold nested lists
        self.declare_parameter('waypoints', [3.0, 3.0, -3.0, 3.0, -3.0, -3.0, 3.0, -3.0])
        self.declare_parameter('speed', 0.3)          # m/s walking speed
        self.declare_parameter('max_turn_rate', 1.0)  # rad/s
        self.declare_parameter('tolerance', 0.2)      # m; how close counts as reached
        self.declare_parameter('loop', True)          # start over after the last waypoint
        self.declare_parameter('pause', 1.0)          # s to stand still at each waypoint
        self.declare_parameter('person', 'human')     # Gazebo model name of the person
        # Places mode (all empty: waypoint mode, as before)
        self.declare_parameter('places_file', '')     # config/places_<world>.yaml
        self.declare_parameter('world_file', '')      # default: worlds/<world in places_file>.sdf
        self.declare_parameter('routines_file', '')   # config/routines_<world>.yaml
        self.declare_parameter('routine', '')         # routine to start with ('' = stand still)
        self.declare_parameter('clearance', 0.45)     # m from walls/furniture to the person's centre
        self.declare_parameter('seed', -1)            # shuffle seed; -1 = different every run

        self.speed = self.get_parameter('speed').value
        self.max_turn = self.get_parameter('max_turn_rate').value
        self.tolerance = self.get_parameter('tolerance').value
        self.loop = self.get_parameter('loop').value
        self.pause = self.get_parameter('pause').value

        self.pose = None          # (x, y, yaw) from odometry
        self.pause_until = None   # rclpy Time while standing still
        self.done = False

        person = self.get_parameter('person').value
        self.odom_topic = f'/model/{person}/odometry'
        self.cmd_pub = self.create_publisher(Twist, f'/model/{person}/cmd_vel', 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)

        places_file = self.get_parameter('places_file').value
        if places_file:
            self.setup_places(places_file)
            self.create_timer(0.05, self.step_places)
        else:
            self.setup_waypoints()
            self.create_timer(0.05, self.step_waypoints)

    # --- Waypoint mode --------------------------------------------------------------------

    def setup_waypoints(self):
        flat = list(self.get_parameter('waypoints').value)
        if len(flat) < 2 or len(flat) % 2:
            raise ValueError('waypoints must be a flat list of x, y pairs')
        self.waypoints = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
        self.index = 0
        route = ' -> '.join(f'({x:g}, {y:g})' for x, y in self.waypoints)
        self.get_logger().info(
            f'{len(self.waypoints)} waypoints, speed {self.speed} m/s, loop={self.loop}: {route}')

    def step_waypoints(self):
        cmd = Twist()
        if self.pose is None:
            self.get_logger().info(f'Waiting for {self.odom_topic}...',
                                   throttle_duration_sec=5.0)
        elif self.done:
            pass
        elif self.pause_until is not None:
            if self.get_clock().now() >= self.pause_until:
                self.pause_until = None
        else:
            gx, gy = self.waypoints[self.index]
            cmd, reached = self.walk_towards(gx, gy)
            if reached:
                self.get_logger().info(f'Reached waypoint {self.index + 1}: ({gx:g}, {gy:g})')
                self.next_waypoint()
        self.cmd_pub.publish(cmd)

    def next_waypoint(self):
        self.index += 1
        if self.index == len(self.waypoints):
            if not self.loop:
                self.done = True
                self.get_logger().info('Last waypoint reached, standing still')
                return
            self.index = 0
        self.stand_for(self.pause)

    # --- Shared walking -------------------------------------------------------------------

    def walk_towards(self, gx, gy):
        """Twist that walks toward (gx, gy), and whether the person is already there."""
        cmd = Twist()
        x, y, yaw = self.pose
        if math.hypot(gx - x, gy - y) < self.tolerance:
            return cmd, True
        error = wrap_angle(math.atan2(gy - y, gx - x) - yaw)
        cmd.angular.z = max(-self.max_turn, min(self.max_turn, 2.0 * error))
        # Turn on the spot when facing well away from the point, then walk
        if abs(error) < math.pi / 3:
            cmd.linear.x = self.speed * math.cos(error)
        return cmd, False

    def stand_for(self, seconds):
        if seconds > 0:
            self.pause_until = self.get_clock().now() + Duration(seconds=float(seconds))

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    # --- Places mode ----------------------------------------------------------------------

    def setup_places(self, places_file):
        self.places = Places.from_file(places_file)
        world_file = self.get_parameter('world_file').value
        if not world_file:
            # Imported here so waypoint mode doesn't need the ament index
            from ament_index_python.packages import get_package_share_directory
            world_file = os.path.join(get_package_share_directory('people_follower'),
                                      'worlds', f'{self.places.world}.sdf')
        self.roadmap = RoadMap(self.places.route_points(), load_static_boxes(world_file),
                               self.get_parameter('clearance').value)
        routines_file = self.get_parameter('routines_file').value
        self.routines = load_routines(routines_file) if routines_file else {}
        seed = self.get_parameter('seed').value
        self.random = random.Random(None if seed < 0 else seed)

        self.path = []            # points still to walk to, in order
        self.destination = None   # place name being walked to
        self.stay_after = 0.0     # s to stand once the destination is reached
        self.routine = None       # name of the running routine
        self.steps = []           # its steps still to do this lap
        self.waiting = False      # standing still for a routine step
        self.wait_logged = False

        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.errand_pub = self.create_publisher(String, '/errand/request', 10)
        self.create_subscription(String, '~/go_to', self.on_go_to, 10)
        self.create_subscription(String, '~/routine', self.on_routine, 10)
        self.get_logger().info(
            f'Places mode in {self.places.world}: {", ".join(self.places.names())}; '
            f'routines: {", ".join(sorted(self.routines)) or "none"}')
        start = self.get_parameter('routine').value
        if start:
            self.start_routine(start)
        else:
            self.status('idle: waiting for a place on ~/go_to or a routine on ~/routine')

    def status(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def on_go_to(self, msg):
        if self.routine is not None:
            self.status(f'routine {self.routine} stopped by a go_to command')
        self.routine, self.steps = None, []
        self.go(msg.data, stay=0.0)

    def on_routine(self, msg):
        name = msg.data.strip()
        if name in ('', 'stop'):
            self.routine, self.steps, self.path = None, [], []
            self.pause_until, self.waiting = None, False
            self.status('stopped: standing still')
        else:
            self.start_routine(name)

    def start_routine(self, name):
        if name not in self.routines:
            self.status(f"no routine called '{name}'; known: {', '.join(sorted(self.routines))}")
            return
        self.routine = name
        self.path, self.pause_until, self.waiting = [], None, False
        self.new_lap()
        self.status(f'starting routine {name}')

    def new_lap(self):
        routine = self.routines[self.routine]
        self.steps = list(routine.get('steps') or [])
        if routine.get('shuffle'):
            self.random.shuffle(self.steps)

    def go(self, name, stay):
        """Plan a route from where the person stands to the place called name."""
        try:
            place = self.places.resolve(name)
        except KeyError as e:
            self.status(str(e.args[0]))
            return False
        if self.pose is None:
            self.status(f'not walking to {place.name}: no pose yet')
            return False
        route = self.roadmap.route(self.pose[:2], place.name)
        if route is None:
            self.status(f'no clear route to {place.name} from ({self.pose[0]:.2f}, '
                        f'{self.pose[1]:.2f})')
            return False
        legs = ' -> '.join(f'({x:g}, {y:g})' for x, y in route)
        self.status(f'walking to {place.name} ({place.room}): {legs or "already there"}')
        # Already there: one point where the person stands, so step_places still reports
        # the arrival and runs the stay like any other
        self.path = route or [self.pose[:2]]
        self.destination, self.stay_after = place.name, float(stay)
        self.pause_until, self.waiting = None, False
        return True

    def next_step(self):
        """Start the routine's next step; steps that take no time run straight away."""
        while self.routine is not None:
            if not self.steps:
                if self.routines[self.routine].get('repeat'):
                    self.new_lap()
                    self.status(f'routine {self.routine}: starting another lap')
                    continue
                self.status(f'routine {self.routine} finished: standing still')
                self.routine = None
                return
            step = self.steps.pop(0)
            if 'ask' in step:
                try:
                    place = self.places.resolve(step['ask'])
                except KeyError as e:
                    self.status(str(e.args[0]))
                    continue
                self.errand_pub.publish(String(data=place.name))
                self.status(f'asked the robot to go to {place.name}')
            elif 'wait' in step:
                if float(step['wait']) <= 0:
                    continue    # nothing to wait for, and no pause would ever end it
                self.waiting = True
                self.stand_for(step['wait'])
                self.status(f'waiting {step["wait"]} s')
                return
            elif self.go(step['go'], step.get('stay', 0.0)):
                return

    def step_places(self):
        cmd = Twist()
        if self.pose is None:
            self.get_logger().info(f'Waiting for {self.odom_topic}...',
                                   throttle_duration_sec=5.0)
        elif self.pause_until is not None:
            if self.get_clock().now() >= self.pause_until:
                self.pause_until = None
                self.waiting = False
                self.next_step()
        elif self.path:
            cmd, reached = self.walk_towards(*self.path[0])
            if reached:
                self.path.pop(0)
                if not self.path:
                    cmd = Twist()
                    stay = self.stay_after
                    self.status(f'arrived at {self.destination}'
                                + (f', staying {stay:g} s' if stay > 0 else ''))
                    if stay > 0:
                        self.stand_for(stay)
                    else:
                        self.next_step()
        elif self.routine is not None and not self.waiting:
            # Started before the first odometry arrived, or a step had nowhere to go
            self.next_step()
        self.cmd_pub.publish(cmd)


def raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # Handle Ctrl+C/SIGTERM ourselves instead of rclpy, so the context is still valid
    # for the stop command below. Set explicitly: a process started from a background
    # job inherits SIGINT as ignored, and launch escalates to SIGTERM.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, raise_keyboard_interrupt)
    node = HumanWaypoints()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Gazebo keeps the last velocity, so stop the person. Under launch the bridge
        # may already be gone; launch_human_waypoints.sh also stops it on the Gazebo side.
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
