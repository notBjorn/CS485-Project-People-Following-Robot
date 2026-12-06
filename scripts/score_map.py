#!/usr/bin/env python3
"""Score how well a map lines up with its world file.

    ./scripts/score_map.py src/people_follower/maps/turtlebot4_house.yaml [world] [--min 0.9]

Prints the share of the map's occupied cells that lie within 0.1 m of a box the robot's
lidar can see in the world file (static boxes 0.05-0.35 m up). A map with rooms rotated or
mapped twice scores low (the old auto_map.sh map of turtlebot4_house: 37%); a good one is
above 90%. The world defaults to the map's name. With --min, exits 1 below that share.
"""

import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'people_follower'))
from people_follower.places import load_static_boxes, map_alignment  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('map', help='map yaml')
    parser.add_argument('world', nargs='?', help='world name (default: the map file name)')
    parser.add_argument('--min', type=float, help='exit 1 if the share is below this (0..1)')
    args = parser.parse_args()
    world = args.world or os.path.splitext(os.path.basename(args.map))[0]
    sdf = os.path.join(ROOT, 'src', 'people_follower', 'worlds', f'{world}.sdf')
    boxes = load_static_boxes(sdf, min_height=0.05, max_height=0.35)
    share, cells = map_alignment(args.map, boxes)
    print(f'{args.map}: {share:.0%} of {cells} occupied cells lie on the walls and '
          f"furniture of {world}'s world file")
    if args.min is not None and share < args.min:
        print(f'Below {args.min:.0%}: the map does not line up with the world', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()
