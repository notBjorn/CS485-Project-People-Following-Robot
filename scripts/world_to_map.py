#!/usr/bin/env python3
"""Make a Nav2 map (pgm + yaml) of a world straight from its world file's geometry.

    ./scripts/world_to_map.py turtlebot4_house            # -> src/people_follower/maps/turtlebot4_house.*
    ./scripts/world_to_map.py turtlebot4_house my_name    # -> .../maps/my_name.*
Then ./scripts/build.sh, and launch_nav.sh world:=turtlebot4_house uses it.

Why not SLAM: in turtlebot4_house, mapping with TIAGo (auto_map.sh) gave a map whose rooms
were rotated against each other, even though TIAGo's lidar, odometry and TF all match
Gazebo's true pose exactly. A map drawn from the world file has the walls exactly where
they are, and its frame is the world frame, so places in config/places_<world>.yaml (world
coordinates) are map coordinates with no conversion.

Occupied: every box collision of the world's static models (the building and its
furniture) between min_height and max_height (default 0.05-1.5 m: above the floor slabs,
up to TIAGo's height, below the door lintels). That includes table tops and couch arms the
lidar can't see, so Nav2 doesn't plan under the table, where TIAGo's torso would hit it;
AMCL is unaffected, since it only compares where beams end with the nearest wall.
Free: the floor (the static boxes ending at or below the floor). Unknown: everything else.
Only boxes are drawn: the house is made of boxes; other shapes are reported and skipped.
"""

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'people_follower'))
from people_follower.places import load_static_boxes  # noqa: E402

RESOLUTION = 0.05   # m per cell, as SLAM's maps
MARGIN = 0.5        # m of unknown around the house


def floor_boxes(sdf_path, top=0.01):
    """Static boxes ending at or below the floor: the floor slabs, i.e. where free space is."""
    everything = load_static_boxes(sdf_path, min_height=-math.inf, max_height=math.inf)
    above_floor = load_static_boxes(sdf_path, min_height=top, max_height=math.inf)
    return [b for b in everything if b not in above_floor]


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


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('world', help='world name (src/people_follower/worlds/<world>.sdf)')
    parser.add_argument('name', nargs='?', help='map name (default: the world name)')
    parser.add_argument('--min-height', type=float, default=0.05)
    parser.add_argument('--max-height', type=float, default=1.5)
    args = parser.parse_args()
    sdf = os.path.join(ROOT, 'src', 'people_follower', 'worlds', f'{args.world}.sdf')
    name = args.name or args.world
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

    with open(out + '.pgm', 'wb') as f:
        f.write(f'P5\n# CREATOR: scripts/world_to_map.py {args.world}\n{width} {height}\n255\n'.encode())
        f.write(pixels)
    with open(out + '.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {RESOLUTION:.3f}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                f'free_thresh: 0.196\n')
    print(f'Wrote {out}.pgm/.yaml: {width} x {height} cells at {RESOLUTION} m, '
          f'x {x0:.2f}..{x0 + width * RESOLUTION:.2f}, y {y0:.2f}..{y0 + height * RESOLUTION:.2f}; '
          f'{len(obstacles)} boxes drawn')
    skipped = skipped_shapes(sdf)
    if skipped:
        print(f'Not drawn (not boxes): {", ".join(skipped)}')
    print('Run ./scripts/build.sh so localization can find it.')


if __name__ == '__main__':
    main()
