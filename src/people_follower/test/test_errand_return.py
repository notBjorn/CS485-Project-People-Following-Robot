"""Check where errand_runner stops when it comes back to the person, on the house map
drawn from the world file (maps/turtlebot4_house, from scripts/world_to_map.py)."""

import math
from pathlib import Path

import pytest

from people_follower.errand_runner import ErrandRunner
from people_follower.places import load_map_grid, Places

PACKAGE = Path(__file__).resolve().parents[1]
MAP = PACKAGE / 'maps' / 'turtlebot4_house.yaml'
MASK = PACKAGE / 'maps' / 'turtlebot4_house_keepout.yaml'
PLACES = PACKAGE / 'config' / 'places_turtlebot4_house.yaml'
KITCHEN = (10.4, 0.2)   # where the robot comes back from in the demo's errand


@pytest.fixture(scope='module')
def runner():
    # Only the map geometry is under test: skip Node.__init__ (no ROS context needed) and
    # set what approach_spot, free_spot and in_view read
    node = ErrandRunner.__new__(ErrandRunner)
    node.map = load_map_grid(MAP)
    node.mask = load_map_grid(MASK)
    node.approach_m, node.clearance_m = 1.0, 0.45
    return node


@pytest.fixture(scope='module')
def places():
    return Places.from_file(PLACES)


def test_view_stops_at_walls_and_passes_doorways(runner):
    assert not runner.in_view((2.5, 1.5), (2.5, 2.5))     # living room / bedroom wall
    assert runner.in_view((1.05, 1.4), (1.05, 2.9))       # through the bedroom door
    assert runner.in_view((2.7, 0.0), (4.2, 0.0))         # through the arch


@pytest.mark.parametrize('room', ['living_room', 'dining_room', 'bedroom', 'bathroom', 'kitchen'])
def test_comes_back_to_a_free_spot_in_the_persons_room(runner, places, room):
    person = (places.resolve(room).x, places.resolve(room).y)
    spot = runner.approach_spot(person, KITCHEN)
    assert spot is not None
    assert math.dist(spot, person) == pytest.approx(runner.approach_m)
    assert runner.free_spot(*spot) and runner.in_view(spot, person)
    assert places.room_at(*spot) == room


@pytest.mark.parametrize('robot, expected', [((0.0, 3.0), (0.0, 1.0)), ((0.0, -3.0), (0.0, -1.0))])
def test_stops_on_the_robots_side_of_the_person(runner, robot, expected):
    # In the living room, between the couch (x = -1) and the table (x = 1): east and west
    # of the person are blocked, north and south are open
    spot = runner.approach_spot((0.0, 0.0), robot)
    assert spot == pytest.approx(expected, abs=1e-6)


def test_no_free_spot_east_of_the_living_room_spot(runner):
    # The table along x = 1 leaves no room 1 m east of (0, 0): the spot must move round
    assert not runner.free_spot(1.0, 0.0)
    assert runner.free_spot(*runner.approach_spot((0.0, 0.0), (3.0, 0.0)))


def test_never_stops_behind_a_wall_from_the_person(runner, places):
    # Person just inside the bedroom, robot just the other side of the wall: the
    # nearest spot 1 m away would be in the living room, out of the person's view
    person = (2.5, 2.6)
    spot = runner.approach_spot(person, (2.5, 1.0))
    assert spot is not None
    assert places.room_at(*spot) == 'bedroom'
    assert runner.in_view(spot, person)


def test_estimate_off_the_floor_moves_onto_it(runner, places):
    # A live run's estimate from the kitchen, 9.9 m and two walls away from the person
    # (really at (1.01, 3.82)): outside the house, beyond the bedroom's north wall
    estimate = (2.50, 6.75)
    floor = runner.on_floor(estimate)
    assert floor is not None and places.room_at(*floor) == 'bedroom'
    assert math.dist(floor, estimate) < 1.5
    spot = runner.approach_spot(floor, KITCHEN)
    assert spot is not None and places.room_at(*spot) == 'bedroom'


def test_estimate_on_the_floor_stays(runner):
    assert runner.on_floor((1.0, 4.0)) == (1.0, 4.0)
    assert runner.on_floor((50.0, 50.0)) is None   # nowhere near the house


def test_never_stops_under_the_table(runner):
    # Person just north of the dining table (top centred on (6, 0)): the spots 1 m south
    # of them are under the table top, which the lidar can't see but the mask holds
    person = (6.0, 1.3)
    assert runner.kept_out(6.0, 0.3)
    spot = runner.approach_spot(person, (6.0, -1.5))
    assert spot is not None and not runner.kept_out(*spot)

