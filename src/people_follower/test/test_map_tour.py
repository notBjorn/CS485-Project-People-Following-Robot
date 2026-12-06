"""Check map_tour's visiting order (scripts/map_house.sh) on turtlebot4_house."""

import math
from pathlib import Path

from people_follower.map_tour import path_length, START, tour_order
from people_follower.places import load_static_boxes, Places, RoadMap

PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds' / 'turtlebot4_house.sdf'
PLACES = PACKAGE / 'config' / 'places_turtlebot4_house.yaml'


def tour():
    places = Places.from_file(PLACES)
    points = places.route_points()
    points[START] = (0.0, 0.0)
    roadmap = RoadMap(points, load_static_boxes(WORLD), 0.45)
    return places, roadmap, tour_order(roadmap, (0.0, 0.0), places.names())


def test_visits_every_place_once():
    places, _, (order, unreachable) = tour()
    assert not unreachable
    assert sorted(name for name, _ in order) == sorted(places.names())


def test_goes_to_the_nearest_place_next():
    _, roadmap, (order, _) = tour()
    here = (0.0, 0.0)
    left = {name for name, _ in order}
    for name, route in order:
        chosen = path_length([here] + route)
        for other in left - {name}:
            other_route = roadmap.route(here, other)
            assert chosen <= path_length([here] + other_route) + 1e-9, (name, other)
        left.discard(name)
        here = roadmap.points[name]


def test_can_get_back_to_the_start():
    _, roadmap, (order, _) = tour()
    last = roadmap.points[order[-1][0]]
    route = roadmap.route(last, START)
    assert route and math.dist(route[-1], (0.0, 0.0)) < 1e-9
