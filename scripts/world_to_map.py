#!/usr/bin/env python3
"""Make a Nav2 map, or a Nav2 keepout mask, (pgm + yaml) of a world from its world file.

    ./scripts/world_to_map.py turtlebot4_house --keepout  # -> src/people_follower/maps/turtlebot4_house_keepout.*
    ./scripts/world_to_map.py turtlebot4_house            # -> src/people_follower/maps/turtlebot4_house.*
    ./scripts/world_to_map.py turtlebot4_house my_name    # -> .../maps/my_name.*
Then ./scripts/build.sh.

Keepout mask (--keepout): what the robot could hit but its base lidar can't see, so
neither SLAM nor the obstacle layer ever puts it in a costmap: table tops, shelves. These
are static boxes in the robot's height band (min_height..max_height) that don't reach down
to the lidar's height (--lidar-band, around TIAGo's laser at 0.095 m), less any part of them
over a box the lidar does see (a couch's arms over its seat, a TV on its stand): the
costmap already inflates what's under those. tiago.launch.py
loads maps/<map>_keepout.yaml with Nav2's KeepoutFilter when it finds one next to the map.
Nav2 applies costmap filters after the inflation layer, so keepout cells get no inflation:
the mask therefore marks where the robot's centre may not go, each box grown by --grow
(TIAGo's 0.3 m radius plus a margin). Walls are left out: the lidar sees them, so they are
in the SLAM map and inflated normally, and growing them would close the doorways.
In a real home someone draws this mask by hand; in the sim the world file stands in.

Map (default): the house's map is the SLAM map, made by driving the robot round; this map
drawn from the world file is a fallback. Occupied: every box collision of the world's static models (the building and its
furniture) between min_height and max_height (default 0.05-1.5 m: above the floor slabs,
up to TIAGo's height, below the door lintels). That includes table tops and couch arms the
lidar can't see, so Nav2 doesn't plan under the table, where TIAGo's torso would hit it;
AMCL is unaffected, since it only compares where beams end with the nearest wall.
Free: the floor (the static boxes ending at or below the floor). Unknown: everything else.
Only boxes are drawn: the house is made of boxes; other shapes are reported and skipped.
The frame of both is the world frame, so places in config/places_<world>.yaml (world
coordinates) are map coordinates with no conversion.
"""

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'people_follower'))
from people_follower.places import load_static_boxes, point_box_distance  # noqa: E402

RESOLUTION = 0.05   # m per cell, as SLAM's maps
MARGIN = 0.5        # m of unknown around the house


def floor_boxes(sdf_path, top=0.01):
    """Static boxes ending at or below the floor: the floor slabs, i.e. where free space is."""
    everything = load_static_boxes(sdf_path, min_height=-math.inf, max_height=math.inf)
    above_floor = load_static_boxes(sdf_path, min_height=top, max_height=math.inf)
    return [b for b in everything if b not in above_floor]


def overhangs(sdf_path, min_height, max_height, lidar_band):
    """Static boxes the robot could hit that don't reach its base lidar's height (in the
    robot's height band, not in the lidar's: table tops, shelves), and the boxes that do
    reach the lidar's height (what it sees)."""
    within = load_static_boxes(sdf_path, min_height=min_height, max_height=max_height)
    seen = load_static_boxes(sdf_path, min_height=lidar_band[0], max_height=lidar_band[1])
    return [b for b in within if b not in seen], seen


def keepout_pixels(boxes, seen, grow, x0, y0, width, height):
    """Mask pixels: 0 (lethal) within grow of the parts of boxes the lidar can't see,
    254 (free) everywhere else. Also returns the names of the boxes with such parts.

    A part of a box over a seen box (within a cell of it) is left out. The costmap
    inflates the seen box already, with costs that fall off with distance; the mask's
    lethal cells have no such slope round them, and masking the couch's arms that way
    left MPPI no trajectory out of the remote's spot."""
    # Cells a box covers (its edge within half a cell of the centre, so boxes thinner
    # than a cell, like chair backs, still cover some) and the lidar can't see
    hidden, names = set(), set()
    for b in boxes:
        xs, ys = zip(*b.corners())
        c0, c1 = int((min(xs) - x0) / RESOLUTION) - 1, int((max(xs) - x0) / RESOLUTION) + 1
        r0, r1 = int((min(ys) - y0) / RESOLUTION) - 1, int((max(ys) - y0) / RESOLUTION) + 1
        for col in range(max(c0, 0), min(c1 + 1, width)):
            for r in range(max(r0, 0), min(r1 + 1, height)):
                p = (x0 + (col + 0.5) * RESOLUTION, y0 + (r + 0.5) * RESOLUTION)
                if (point_box_distance(p, b) <= RESOLUTION / 2
                        and not any(point_box_distance(p, s) <= RESOLUTION for s in seen)):
                    hidden.add((r, col))
                    names.add(b.name)
    # Grow them: every cell within grow of a hidden cell's centre
    k = int(math.ceil(grow / RESOLUTION))
    disk = [(dr, dc) for dr in range(-k, k + 1) for dc in range(-k, k + 1)
            if math.hypot(dr, dc) * RESOLUTION <= grow]
    pixels = bytearray([254]) * (width * height)
    for r, col in hidden:
        for dr, dc in disk:
            rr, cc = r + dr, col + dc
            if 0 <= rr < height and 0 <= cc < width:
                # rr counts up from y0; PGM rows run top (max y) to bottom
                pixels[(height - 1 - rr) * width + cc] = 0
    return pixels, sorted(names)


def skipped_shapes(sdf_path):
    """Names of static collisions that aren't boxes (not drawn)."""
    world = ET.parse(sdf_path).getroot().find('world')
    names = []
    for model in world.findall('model'):
        static = model.find('static')
        if static is None or static.text.strip() != 'true':
            continue
        for collision in model.iter('collision'):
            if collision.find('geometry/box') is None:
                names.append(f"{model.get('name')}/{collision.get('name')}")
    return names


def write(out, name, world, pixels, width, height, x0, y0):
    """Write out.pgm and out.yaml (Nav2 map_server format, trinary)."""
    with open(out + '.pgm', 'wb') as f:
        f.write(f'P5\n# CREATOR: scripts/world_to_map.py {world}\n{width} {height}\n255\n'.encode())
        f.write(pixels)
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION:.3f}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                f'free_thresh: 0.196\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('world', help='world name (src/people_follower/worlds/<world>.sdf)')
    parser.add_argument('name', nargs='?', help='map name (default: the world name)')
    parser.add_argument('--min-height', type=float, default=0.05)
    parser.add_argument('--max-height', type=float, default=1.5)
    parser.add_argument('--keepout', action='store_true',
                        help='write a Nav2 keepout mask (<world>_keepout) instead of a map')
    parser.add_argument('--grow', type=float, default=0.35,
                        help='keepout: m to grow each box by (robot radius + margin)')
    parser.add_argument('--lidar-band', type=float, nargs=2, default=[0.05, 0.15],
                        metavar=('LOW', 'HIGH'),
                        help="keepout: heights (m) the base lidar sees; boxes reaching into it are left out")
    args = parser.parse_args()
    sdf = os.path.join(ROOT, 'src', 'people_follower', 'worlds', f'{args.world}.sdf')
    name = args.name or (f'{args.world}_keepout' if args.keepout else args.world)
    out = os.path.join(ROOT, 'src', 'people_follower', 'maps', name)

    obstacles = load_static_boxes(sdf, min_height=args.min_height, max_height=args.max_height)
    floors = floor_boxes(sdf)
    if not floors:
        sys.exit(f'No floor boxes in {sdf}: nothing to mark as free')
    corners = [c for b in floors + obstacles for c in b.corners()]
    x0 = min(c[0] for c in corners) - MARGIN
    y0 = min(c[1] for c in corners) - MARGIN
    width = math.ceil((max(c[0] for c in corners) + MARGIN - x0) / RESOLUTION)
    height = math.ceil((max(c[1] for c in corners) + MARGIN - y0) / RESOLUTION)

    if args.keepout:
        boxes, seen = overhangs(sdf, args.min_height, args.max_height, args.lidar_band)
        pixels, names = keepout_pixels(boxes, seen, args.grow, x0, y0, width, height)
        write(out, name, args.world, pixels, width, height, x0, y0)
        print(f'Wrote keepout mask {out}.pgm/.yaml: {len(names)} boxes the lidar can\'t see '
              f'(all or part), grown by {args.grow} m: {", ".join(names)}')
        left_out = sorted({b.name for b in boxes} - set(names))
        if left_out:
            print(f'Left out (over something the lidar sees): {", ".join(left_out)}')
        print('Run ./scripts/build.sh so the launch finds it.')
        return

    # PGM rows run top (max y) to bottom; Nav2 trinary: 0 occupied, 254 free, 205 unknown
    pixels = bytearray([205]) * (width * height)
    for row in range(height):
        y = y0 + (height - row - 0.5) * RESOLUTION
        for col in range(width):
            p = (x0 + (col + 0.5) * RESOLUTION, y)
            if any(b.contains(p) for b in obstacles):
                pixels[row * width + col] = 0
            elif any(b.contains(p) for b in floors):
                pixels[row * width + col] = 254
    # Box outlines thinner than a cell (chair legs are 4 cm) can fall between cell centres:
    # mark the cell under each box's centre and corners too, so nothing vanishes
    for b in obstacles:
        for px, py in [(b.cx, b.cy)] + b.corners():
            col, row = int((px - x0) / RESOLUTION), height - 1 - int((py - y0) / RESOLUTION)
            if 0 <= col < width and 0 <= row < height:
                pixels[row * width + col] = 0

    write(out, name, args.world, pixels, width, height, x0, y0)
    print(f'Wrote {out}.pgm/.yaml: {width} x {height} cells at {RESOLUTION} m, '
          f'x {x0:.2f}..{x0 + width * RESOLUTION:.2f}, y {y0:.2f}..{y0 + height * RESOLUTION:.2f}; '
          f'{len(obstacles)} boxes drawn')
    skipped = skipped_shapes(sdf)
    if skipped:
        print(f'Not drawn (not boxes): {", ".join(skipped)}')
    print('Run ./scripts/build.sh so localization can find it.')


if __name__ == '__main__':
    main()
