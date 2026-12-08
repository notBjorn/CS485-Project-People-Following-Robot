"""Check the house's places file against the house's world file (people_follower/places.py)."""

import math
from pathlib import Path

import pytest
import yaml

from people_follower.places import clearance, load_static_boxes, normalize, Place, Places, RoadMap

PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds' / 'turtlebot4_house.sdf'
PLACES = PACKAGE / 'config' / 'places_turtlebot4_house.yaml'
HAND_ROUTE = PACKAGE / 'config' / 'human_waypoints_house.yaml'
PERSON_START = (0.0, 1.0)   # the person's pose in turtlebot4_house.sdf
PERSON_CLEARANCE = 0.45     # m from the person's centre, as in human_waypoints_house.yaml
SPOT_CLEARANCE = 0.5        # m: room for TIAGo's 0.3 m radius and a margin


@pytest.fixture(scope='module')
def places():
    return Places.from_file(PLACES)


@pytest.fixture(scope='module')
def boxes():
    return load_static_boxes(WORLD)


@pytest.fixture(scope='module')
def roadmap(places, boxes):
    return RoadMap(places.route_points(), boxes, PERSON_CLEARANCE)


def test_world_matches_places_file(places):
    assert places.world == WORLD.stem


def test_names_and_aliases_resolve(places):
    assert normalize('  The Pill-Bottle ') == 'pill_bottle'
    assert places.resolve('The pill bottle').name == 'pill_bottle'
    assert places.resolve('meds').name == 'pill_bottle'
    assert places.resolve('Kitchen').name == 'kitchen'
    assert places.resolve('kitchen_glass').name == 'glass'
    with pytest.raises(KeyError, match='Known places'):
        places.resolve('garage')


def test_aliases_are_unique(places):
    # Two places claiming one alias would make "go to <alias>" depend on file order
    seen = {}
    for place in places.places.values():
        for alias in [place.name] + place.aliases:
            key = normalize(alias)
            assert key not in seen, f'{alias} is used by {seen.get(key)} and {place.name}'
            seen[key] = place.name


def test_geometry_agrees_with_the_hand_made_route(boxes):
    # human_waypoints_house.yaml says every leg keeps 0.45 m from walls and furniture.
    # If the box parsing were off (poses, rotations, lintels), these legs would fail.
    params = yaml.safe_load(HAND_ROUTE.read_text())['human_waypoints']['ros__parameters']
    flat = params['waypoints']
    route = [PERSON_START] + [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
    for a, b in zip(route, route[1:]):
        assert clearance(a, b, boxes) >= PERSON_CLEARANCE - 1e-6, f'leg {a} -> {b}'
    # And a leg straight through the living room's north wall must not pass
    assert clearance((0.0, 0.0), (0.0, 4.0), boxes) == 0.0


def test_places_are_open_floor_in_their_room(places, boxes):
    for place in places.places.values():
        spot = (place.x, place.y)
        assert clearance(spot, spot, boxes) >= SPOT_CLEARANCE, place.name
        assert place.room is not None and place.room == places.room_at(*spot), place.name


def test_objects_are_faced_and_within_reach(places):
    objects = [p for p in places.places.values() if p.is_object]
    assert {p.name for p in objects} == {'pill_bottle', 'glass', 'remote'}
    for place in objects:
        ox, oy, _ = place.object_xyz
        assert places.room_at(ox, oy) == place.room, place.name
        bearing = math.degrees(math.atan2(oy - place.y, ox - place.x))
        off = (bearing - place.yaw_deg + 180) % 360 - 180
        assert abs(off) < 15, f'{place.name} faces {off:.0f} deg away from its object'
        assert math.dist((place.x, place.y), (ox, oy)) < 1.0, place.name


def test_every_place_reachable_from_the_person_start(places, roadmap, boxes):
    for name in places.names():
        route = roadmap.route(PERSON_START, name)
        assert route, f'no route to {name}'
        legs = [PERSON_START] + route
        for a, b in zip(legs, legs[1:]):
            assert clearance(a, b, boxes) >= PERSON_CLEARANCE - 1e-6, f'{name}: {a} -> {b}'


def crossings(points, axis, at):
    """Where a polyline crosses the line {axis} = at: the other coordinate of each crossing."""
    other = 1 - axis
    found = []
    for a, b in zip(points, points[1:]):
        if (a[axis] - at) * (b[axis] - at) < 0:
            t = (at - a[axis]) / (b[axis] - a[axis])
            found.append(a[other] + t * (b[other] - a[other]))
    return found


def test_routes_go_through_the_doorways(roadmap):
    # Living room -> bedroom crosses the wall at y = 2 once, inside the door (x 0.6-1.5)
    route = [(0.0, 0.0)] + roadmap.route((0.0, 0.0), 'bedroom')
    xs = crossings(route, axis=1, at=2.0)
    assert len(xs) == 1 and 0.6 + 0.45 - 1e-6 <= xs[0] <= 1.5 - 0.45 + 1e-6, xs
    # Living room -> kitchen: through the arch (y -0.6..0.6 at x = 3.6) and the kitchen
    # door (y 0.6-1.8 at x = 8.675), keeping 0.45 m from their frames
    route = [(0.0, 0.0)] + roadmap.route((0.0, 0.0), 'kitchen')
    arch = crossings(route, axis=0, at=3.6)
    door = crossings(route, axis=0, at=8.675)
    assert len(arch) == 1 and -0.6 + 0.45 - 1e-6 <= arch[0] <= 0.6 - 0.45 + 1e-6, arch
    assert len(door) == 1 and 0.6 + 0.45 - 1e-6 <= door[0] <= 1.8 - 0.45 + 1e-6, door


def test_route_to_where_you_stand_is_empty(places, roadmap):
    kitchen = places.resolve('kitchen')
    assert roadmap.route((kitchen.x, kitchen.y), 'kitchen') == []


def test_routines_name_real_places(places):
    # A typo in a routine would only show up mid-demo, as a skipped step
    from people_follower.human_waypoints import load_routines
    routines = load_routines(PACKAGE / 'config' / 'routines_turtlebot4_house.yaml')
    assert {'tour', 'morning', 'day', 'errand'} <= set(routines)
    for name, routine in routines.items():
        assert routine.get('steps'), f'routine {name} has no steps'
        for step in routine['steps']:
            for key in ('go', 'ask'):
                if key in step:
                    places.resolve(step[key])   # raises KeyError for an unknown place
            if 'wait' in step:
                assert float(step['wait']) > 0, f'{name}: wait must be positive'


def test_places_can_move_while_running(places):
    # A later object-memory node moves an object to where the robot saw it
    moved = Places.from_file(PLACES)
    moved.set_place(Place('glass', 10.0, 1.4, 90.0, object_xyz=(10.0, 1.8, 0.85),
                          aliases=['cup']))
    glass = moved.resolve('cup')
    assert (glass.x, glass.y, glass.room) == (10.0, 1.4, 'kitchen')
    assert places.resolve('cup').x == 10.8   # the original is untouched
