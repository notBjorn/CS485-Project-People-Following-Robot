"""Check turtlebot4_house's map (SLAM, scripts/map_house.sh) and keepout mask
(scripts/world_to_map.py --keepout) against the world file and the places file."""

import collections
from pathlib import Path

import numpy as np
import pytest

from people_follower.person_keepout import person_mask
from people_follower.places import load_map_grid, load_static_boxes, map_alignment, Places

PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds' / 'turtlebot4_house.sdf'
MAP = PACKAGE / 'maps' / 'turtlebot4_house.yaml'
MASK = PACKAGE / 'maps' / 'turtlebot4_house_keepout.yaml'
PLACES = PACKAGE / 'config' / 'places_turtlebot4_house.yaml'
ROBOT_RADIUS = 0.3   # TIAGo's base, as in config/tiago/nav2_overrides.yaml
START = (0.0, 0.0)   # where map_house.sh starts the robot, and the living room's spot


@pytest.fixture(scope='module')
def house_map():
    return load_map_grid(MAP)


@pytest.fixture(scope='module')
def mask():
    return load_map_grid(MASK)


def blocked_at(grid, x, y):
    """Whether (x, y) is blocked on a map from load_map_grid (off the map counts)."""
    cells, res, ox, oy = grid
    r, c = int((y - oy) / res), int((x - ox) / res)
    return not (0 <= r < cells.shape[0] and 0 <= c < cells.shape[1]) or bool(cells[r, c])


def centre_free(house_map, mask):
    """Where the robot's centre may be: at least its radius from anything blocked on the
    map (as Nav2's inflation keeps it), and free on the keepout mask."""
    cells, res, ox, oy = house_map
    k = int(np.ceil(ROBOT_RADIUS / res))
    near = np.zeros_like(cells)
    # Grow the blocked cells by the robot's radius: OR of the grid shifted by each offset
    # within the radius
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            if (dr * dr + dc * dc) * res * res > ROBOT_RADIUS ** 2:
                continue
            shifted = np.roll(np.roll(cells, dr, axis=0), dc, axis=1)
            near |= shifted
    free = ~near
    rows, cols = np.nonzero(free)
    for r, c in zip(rows, cols):
        if blocked_at(mask, ox + (c + 0.5) * res, oy + (r + 0.5) * res):
            free[r, c] = False
    return free


def test_map_lines_up_with_the_world():
    boxes = load_static_boxes(WORLD, min_height=0.05, max_height=0.35)
    share, cells = map_alignment(MAP, boxes)
    assert cells > 1000            # a whole house, not a corner of one
    assert share >= 0.9            # the old, rotated SLAM map scored 0.37


def test_keepout_covers_what_the_lidar_cant_see(mask):
    # The dining table's top (the lidar sees only its legs), and a margin round it
    assert blocked_at(mask, 6.0, 0.0)
    assert blocked_at(mask, 6.0, 0.95)
    # A chair seat (the lidar sees only the chair's legs)
    assert blocked_at(mask, 5.7, 0.75)
    # The doorways stay open: the walls are on the map, not in the mask
    for door in [(1.05, 2.0), (7.05, 2.0), (3.6, 0.0), (8.675, 1.2)]:
        assert not blocked_at(mask, *door), door
    # Parts that sit over something the lidar sees stay out of the mask: the costmap
    # already inflates what's under them. (Masking the couch's arms walled the robot in
    # at the remote's spot.)
    for spot in [(0.75, 0.0),     # beside the couch's seat, under its arms and back
                 (0.65, -0.9),    # in front of the couch's south arm (the remote's spot)
                 (-0.8, 0.0),     # in front of the TV, on its stand
                 (2.1, 5.8)]:     # beside the bed's headboard
        assert not blocked_at(mask, *spot), spot


def cell_of(grid, x, y):
    """(row, col) of (x, y) on a map from load_map_grid."""
    _, res, ox, oy = grid
    return int((y - oy) / res), int((x - ox) / res)


def reachable(free, start):
    """Cells the robot's centre can reach from start (row, col) over free cells."""
    assert free[start]
    seen, queue = {start}, collections.deque([start])
    while queue:
        r, c = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n = (r + dr, c + dc)
            if (0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1]
                    and n not in seen and free[n]):
                seen.add(n)
                queue.append(n)
    return seen


def test_every_place_is_reachable_for_the_robot(house_map, mask):
    free = centre_free(house_map, mask)
    cell = lambda x, y: cell_of(house_map, x, y)  # noqa: E731
    seen = reachable(free, cell(*START))
    places = Places.from_file(PLACES)
    unreachable = [name for name in places.names()
                   if cell(places.resolve(name).x, places.resolve(name).y) not in seen]
    assert not unreachable, f'not reachable from {START} on the map + mask: {unreachable}'


def test_person_in_the_gap_by_the_couch_closes_it(house_map, mask):
    # The person at their start spot, (0, 1), between the bedroom door and the remote's
    # spot. Nav2 squeezed between them and the couch with 2 cm to spare. With their no-go
    # circle (person_keepout's defaults: 0.5 m of space plus the 0.3 m robot radius) that
    # gap is closed, but the remote can still be reached from the bedroom, round the
    # other side of the couch.
    static, res, ox, oy = mask
    circle = person_mask(static, res, ox, oy, centre=(0.0, 1.0), core=0.8, ring=0.5) >= 100
    free = centre_free(house_map, (circle, res, ox, oy))
    places = Places.from_file(PLACES)
    bedroom, remote = places.resolve('bedroom'), places.resolve('remote')
    assert not free[cell_of(house_map, 0.53, 0.82)]   # where the robot pressed against them
    seen = reachable(free, cell_of(house_map, bedroom.x, bedroom.y))
    assert cell_of(house_map, remote.x, remote.y) in seen
