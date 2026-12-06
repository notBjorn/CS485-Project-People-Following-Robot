"""Named places in a world, shared by the robot (errands) and the simulated person.

A places file (config/places_<world>.yaml) names the rooms and objects of one world:

    world: turtlebot4_house            # worlds/<world>.sdf, used for the person's routes
    rooms:                             # floor areas, for "which room is this point in"
      kitchen: {x: [8.6, 12.75], y: [-2.0, 2.0]}
    places:                            # where to stand, in the world frame (= the map frame)
      kitchen: {x: 10.4, y: 0.2, yaw: 0}         # yaw in degrees: 0 = +x, 90 = +y
      pill_bottle:
        x: 4.6
        y: 5.0
        yaw: 111                       # facing the object
        object: [4.3, 5.8, 0.55]       # where the object itself is
        aliases: [pills, medicine]
    waypoints:                         # extra corners the person's routes may use
      bedroom_east: [4.6, 3.3]

The robot drives to a place's (x, y, yaw) with Nav2, which plans its own path on the map.
The person has no planner, so RoadMap connects the places and waypoints with straight
legs that keep a clearance from every wall and piece of furniture in the world file, and
routes along them (through the doorways) with Dijkstra.

Places can be changed while running (Places.set_place), so a later node that remembers
where the robot saw an object can move it there.
"""

from dataclasses import dataclass, field
from pathlib import Path
import heapq
import math
import xml.etree.ElementTree as ET

import yaml


def normalize(name):
    """Lower-case a spoken-style name into a key: 'The Pill Bottle' -> 'pill_bottle'."""
    words = name.strip().lower().replace('-', ' ').replace('_', ' ').split()
    if words and words[0] == 'the':
        words = words[1:]
    return '_'.join(words)


@dataclass
class Place:
    name: str
    x: float
    y: float
    yaw_deg: float = 0.0
    room: str = None
    object_xyz: tuple = None           # set for objects: where the object itself is
    aliases: list = field(default_factory=list)

    @property
    def is_object(self):
        return self.object_xyz is not None


class Places:
    """The places, rooms and route waypoints of one world, looked up by name or alias."""

    def __init__(self, data):
        self.world = data.get('world')
        self.rooms = {name: (tuple(r['x']), tuple(r['y']))
                      for name, r in (data.get('rooms') or {}).items()}
        self.places = {}
        self.aliases = {}
        for name, p in (data.get('places') or {}).items():
            obj = p.get('object')
            self.set_place(Place(
                name=name, x=float(p['x']), y=float(p['y']),
                yaw_deg=float(p.get('yaw', 0.0)),
                room=p.get('room'),
                object_xyz=tuple(float(v) for v in obj) if obj is not None else None,
                aliases=list(p.get('aliases') or [])))
        self.waypoints = {name: (float(xy[0]), float(xy[1]))
                          for name, xy in (data.get('waypoints') or {}).items()}

    @classmethod
    def from_file(cls, path):
        with open(path) as f:
            return cls(yaml.safe_load(f))

    def set_place(self, place):
        """Add or replace a place. A place without a room gets the room it stands in."""
        if place.room is None:
            place.room = self.room_at(place.x, place.y)
        self.places[place.name] = place
        for alias in [place.name] + place.aliases:
            self.aliases[normalize(alias)] = place.name

    def resolve(self, name):
        """Return the Place called name (or one of its aliases). Raises KeyError if none."""
        key = self.aliases.get(normalize(name))
        if key is None:
            raise KeyError(f"No place called '{name}'. Known places: {', '.join(self.names())}")
        return self.places[key]

    def names(self):
        return sorted(self.places)

    def room_at(self, x, y):
        """Name of the room whose floor area holds (x, y), or None outside every room."""
        for name, ((x0, x1), (y0, y1)) in self.rooms.items():
            if x0 <= x <= x1 and y0 <= y <= y1:
                return name
        return None

    def route_points(self):
        """Every point the person's routes may use: places (by name) and waypoints."""
        points = {name: (p.x, p.y) for name, p in self.places.items()}
        points.update(self.waypoints)
        return points


# --- World geometry ---------------------------------------------------------------------

@dataclass
class Box:
    """A box's footprint on the floor: centre, half-sizes and yaw (radians)."""
    name: str
    cx: float
    cy: float
    hx: float
    hy: float
    yaw: float = 0.0

    def corners(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.cx + dx * c - dy * s, self.cy + dx * s + dy * c)
                for dx, dy in ((self.hx, self.hy), (-self.hx, self.hy),
                               (-self.hx, -self.hy), (self.hx, -self.hy))]

    def contains(self, p):
        # Rotate the point into the box's frame, where the box is axis-aligned
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = p[0] - self.cx, p[1] - self.cy
        return abs(dx * c + dy * s) <= self.hx and abs(-dx * s + dy * c) <= self.hy


def _pose(element):
    """(x, y, z, yaw) of an SDF element's <pose>, or zeros if it has none."""
    pose = element.find('pose')
    if pose is None or not (pose.text or '').strip():
        return 0.0, 0.0, 0.0, 0.0
    values = [float(v) for v in pose.text.split()] + [0.0] * 6
    yaw = math.radians(values[5]) if pose.get('degrees') == 'true' else values[5]
    return values[0], values[1], values[2], yaw


def _compose(parent, child):
    """Child pose (x, y, z, yaw) given relative to parent, in the parent's frame."""
    px, py, pz, pyaw = parent
    cx, cy, cz, cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    return px + cx * c - cy * s, py + cx * s + cy * c, pz + cz, pyaw + cyaw


def load_static_boxes(sdf_path, min_height=0.05, max_height=1.9):
    """Floor footprints of every box collision in the world's static models.

    Static models are the building and its furniture; the loose objects and the people
    are not static. Only boxes reaching into the walker's height band count: ones ending
    below min_height are the floor slabs (which would cover every point), and ones
    starting above max_height are door lintels a person walks under. Roll and pitch are
    ignored: the house has none.
    """
    world = ET.parse(sdf_path).getroot().find('world')
    boxes = []
    for model in world.findall('model'):
        static = model.find('static')
        if static is None or static.text.strip() != 'true':
            continue
        model_pose = _pose(model)
        for link in model.findall('link'):
            link_pose = _compose(model_pose, _pose(link))
            for collision in link.findall('collision'):
                size = collision.find('geometry/box/size')
                if size is None:
                    continue
                sx, sy, sz = (float(v) for v in size.text.split())
                x, y, z, yaw = _compose(link_pose, _pose(collision))
                if z + sz / 2 <= min_height or z - sz / 2 >= max_height:
                    continue
                boxes.append(Box(collision.get('name'), x, y, sx / 2, sy / 2, yaw))
    return boxes


def _point_segment_distance(p, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    length_sq = abx * abx + aby * aby
    t = 0.0 if length_sq == 0.0 else max(0.0, min(1.0, (
        (p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / length_sq))
    return math.hypot(p[0] - (a[0] + t * abx), p[1] - (a[1] + t * aby))


def _segments_cross(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return (side(a, b, c) * side(a, b, d) < 0) and (side(c, d, a) * side(c, d, b) < 0)


def segment_box_distance(a, b, box):
    """Shortest distance from the segment a-b to the box's footprint (0 if they touch)."""
    corners = box.corners()
    if box.contains(a) or box.contains(b):
        return 0.0
    edges = list(zip(corners, corners[1:] + corners[:1]))
    if any(_segments_cross(a, b, c, d) for c, d in edges):
        return 0.0
    # Two convex shapes that don't touch are closest at a corner of one of them
    return min([_point_segment_distance(a, c, d) for c, d in edges]
               + [_point_segment_distance(b, c, d) for c, d in edges]
               + [_point_segment_distance(c, a, b) for c in corners])


def point_box_distance(p, box):
    """Distance from point p to the box's footprint (0 inside)."""
    # In the box's own frame it is axis-aligned: the distance is how far p is past each side
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    dx, dy = p[0] - box.cx, p[1] - box.cy
    return math.hypot(max(abs(dx * c + dy * s) - box.hx, 0.0),
                      max(abs(-dx * s + dy * c) - box.hy, 0.0))


def clearance(a, b, boxes):
    """Shortest distance from the segment a-b to any box (inf with no boxes)."""
    return min((segment_box_distance(a, b, box) for box in boxes), default=math.inf)


class RoadMap:
    """Straight legs between named points that keep min_clearance from every box.

    Two points are joined when the straight line between them stays at least
    min_clearance (m, from the walker's centre) from every box, so a route made of legs
    never clips a wall or a piece of furniture. Doorways need a point on each side,
    lined up with the opening.
    """

    def __init__(self, points, boxes, min_clearance=0.45):
        self.points = dict(points)
        self.boxes = boxes
        self.min_clearance = min_clearance
        # Tiny slack, so a leg through the middle of a 0.9 m door (exactly 0.45 m from each
        # frame) still counts despite rounding
        self._needed = min_clearance - 1e-6
        names = list(self.points)
        self.edges = {name: {} for name in names}
        for i, u in enumerate(names):
            for v in names[i + 1:]:
                if clearance(self.points[u], self.points[v], boxes) >= self._needed:
                    length = math.dist(self.points[u], self.points[v])
                    self.edges[u][v] = length
                    self.edges[v][u] = length

    def route(self, start, goal):
        """Shortest list of (x, y) points from start (x, y) to the point named goal.

        The first leg, from start, may keep less clearance than the rest when the walker
        is already closer than that to something (it can always back away the way it came).
        Returns None when goal can't be reached.
        """
        if goal not in self.points:
            raise KeyError(goal)
        if math.dist(start, self.points[goal]) < 1e-9:
            return []
        here = min(self.min_clearance, clearance(start, start, self.boxes)) - 1e-6
        first = {name: math.dist(start, xy) for name, xy in self.points.items()
                 if clearance(start, xy, self.boxes) >= here}
        # Dijkstra from start, over the legs
        best = dict(first)
        previous = {name: None for name in first}
        queue = [(d, name) for name, d in first.items()]
        heapq.heapify(queue)
        done = set()
        while queue:
            d, u = heapq.heappop(queue)
            if u in done:
                continue
            done.add(u)
            if u == goal:
                break
            for v, length in self.edges[u].items():
                if d + length < best.get(v, math.inf):
                    best[v] = d + length
                    previous[v] = u
                    heapq.heappush(queue, (best[v], v))
        if goal not in done:
            return None
        names = [goal]
        while previous[names[-1]] is not None:
            names.append(previous[names[-1]])
        return [self.points[name] for name in reversed(names)]



def load_map_grid(yaml_path, occupied_only=False):
    """Read a Nav2 map file (yaml + binary pgm) as nav2's map_server would in trinary mode.

    Returns (grid, resolution, origin_x, origin_y): grid is a bool numpy array with row 0
    at the lowest y, as in a nav_msgs/OccupancyGrid. It is True wherever the cell isn't
    free (occupied or unknown), or with occupied_only, only where it is occupied.
    """
    import numpy as np
    import yaml
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    data = (yaml_path.parent / meta['image']).read_bytes()
    # Binary PGM header: P5, width, height, maxval, split by whitespace, '#' comment lines
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b'P5':
        raise ValueError(f'{yaml_path}: only binary PGM maps are supported')
    pos += 1   # exactly one whitespace byte between maxval and the pixels
    width, height = int(fields[1]), int(fields[2])
    pixels = np.frombuffer(data, np.uint8, width * height, pos).reshape(height, width)
    occupancy = (255 - pixels.astype(float)) / 255.0
    if meta.get('negate', 0):
        occupancy = 1.0 - occupancy
    grid = occupancy > meta['occupied_thresh'] if occupied_only else ~(occupancy < meta['free_thresh'])
    # PGM row 0 is the top of the image (highest y); OccupancyGrid row 0 is the lowest y
    return np.flipud(grid), meta['resolution'], meta['origin'][0], meta['origin'][1]


def map_alignment(yaml_path, boxes, tolerance=0.1):
    """How well a map lines up with a world: the share (0..1) of the map's occupied cells
    whose centre is within tolerance (m) of one of boxes (the world's lidar-height boxes),
    and how many occupied cells there are. A map whose rooms are rotated or doubled
    scores low; a good SLAM map scores above 0.9 (furniture drawn bigger than its
    collision box costs a little)."""
    import numpy as np
    occupied, res, ox, oy = load_map_grid(yaml_path, occupied_only=True)
    rows, cols = np.nonzero(occupied)
    if rows.size == 0:
        return 0.0, 0
    near = sum(
        min(point_box_distance((ox + (c + 0.5) * res, oy + (r + 0.5) * res), b) for b in boxes)
        <= tolerance for r, c in zip(rows, cols))
    return near / rows.size, int(rows.size)
