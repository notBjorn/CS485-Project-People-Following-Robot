"""Check person_keepout's mask: the static keepout mask plus the person's no-go circle."""

import numpy as np
import pytest

from people_follower.person_keepout import core_radius, person_mask

RES, OX, OY = 0.05, -2.0, -2.0
STATIC = np.zeros((80, 80), dtype=bool)          # a 4 m square, origin (-2, -2)
STATIC[0:4, 0:4] = True                          # one static keepout patch in a corner


def value(mask, x, y):
    return int(mask[int((y - OY) / RES), int((x - OX) / RES)])


def test_without_the_person_it_is_the_static_mask():
    mask = person_mask(STATIC, RES, OX, OY)
    assert value(mask, -1.95, -1.95) == 100
    assert value(mask, 0.0, 0.0) == 0


def test_core_is_lethal_and_the_ring_fades_out():
    mask = person_mask(STATIC, RES, OX, OY, centre=(0.0, 0.0), core=0.8, ring=0.5, ring_cost=60)
    assert value(mask, 0.0, 0.0) == 100
    assert value(mask, 0.75, 0.0) == 100              # inside the core
    near, mid, far = value(mask, 0.85, 0.0), value(mask, 1.05, 0.0), value(mask, 1.25, 0.0)
    assert 60 >= near > mid > far > 0                 # falls off across the ring
    assert near < 100                                 # not lethal: Nav2 may still pass
    assert value(mask, 1.4, 0.0) == 0                 # beyond the ring
    assert value(mask, -1.95, -1.95) == 100           # the static mask is kept


@pytest.mark.parametrize('robot, expected', [
    (None, 0.8),               # robot unknown: full size
    ((3.0, 0.0), 0.8),         # far away: full size
    ((0.7, 0.0), 0.6),         # inside the full core: shrunk to stay 0.1 m short of it
    ((0.35, 0.0), 0.0),        # very close (following): no core rather than a tiny one
])
def test_core_never_covers_the_robot(robot, expected):
    assert core_radius((0.0, 0.0), robot, 0.8, 0.1) == pytest.approx(expected)
