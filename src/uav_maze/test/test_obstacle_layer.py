import math

import numpy as np

from uav_maze.core.grid_map import GridMap
from uav_maze.core.obstacle_layer import ObstacleLayer

BEAMS = 360
STEP = 2 * math.pi / BEAMS


def scan(value, sector=None, close=None):
    ranges = np.full(BEAMS, value)
    if sector is not None:
        for angle in sector:
            ranges[(angle + 180) % BEAMS] = close
    return ranges


def make_layer():
    return ObstacleLayer(GridMap.empty((-5.0, -5.0, 5.0, 5.0), 0.1), min_hits=3)


def update(layer, ranges, pose=(0.0, 0.0, 0.0)):
    layer.update(pose, ranges, -math.pi, STEP, 0.08)


def test_obstacle_appears_after_min_hits():
    layer = make_layer()
    ranges = scan(math.inf, range(-5, 6), 2.0)
    update(layer, ranges)
    update(layer, ranges)
    assert not layer.occupied().any()
    update(layer, ranges)
    rows, cols = np.nonzero(layer.occupied())
    assert set(cols) <= {69, 70} and 48 <= rows.min() and rows.max() <= 52


def test_removed_obstacle_is_cleared():
    layer = make_layer()
    for _ in range(4):
        update(layer, scan(4.0, range(-5, 6), 2.0))
    for _ in range(6):
        update(layer, scan(4.0))
    assert not layer.occupied()[45:55, 65:75].any()


def test_yaw_is_taken_into_account():
    layer = make_layer()
    for _ in range(3):
        update(layer, scan(math.inf, [0], 2.0), (0.0, 0.0, math.pi / 2))
    rows, cols = np.nonzero(layer.occupied())
    assert rows.tolist() in ([69], [70]) and cols.tolist() in ([49], [50])


def test_nan_and_far_ranges_are_ignored():
    layer = make_layer()
    for value in (math.nan, 9.5, 0.01):
        update(layer, scan(value))
    assert not layer.occupied().any()
