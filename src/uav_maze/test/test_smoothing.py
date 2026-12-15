import numpy as np
import pytest

from uav_maze.core.grid_map import line_is_free
from uav_maze.core.planners import create_planner
from uav_maze.core.smoothing import remove_collinear, smooth


def test_collinear_points_are_removed():
    assert remove_collinear([(0, 0), (0, 1), (0, 2), (1, 3), (2, 4)]) == [(0, 0), (0, 2), (2, 4)]
    assert remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_modes_shorten_path_progressively(wall_grid):
    blocked = wall_grid.inflated(0.3)
    cells = create_planner("A").plan(blocked, (10, 10), (20, 90)).cells
    sizes = [len(smooth(cells, blocked, mode)) for mode in ("off", "single", "until_stable")]
    assert sizes[0] >= sizes[1] >= sizes[2]
    final = smooth(cells, blocked)
    assert final[0] == cells[0] and final[-1] == cells[-1]
    assert all(line_is_free(blocked, a, b) for a, b in zip(final, final[1:]))


def test_free_field_becomes_single_segment():
    free = np.zeros((20, 20), dtype=bool)
    cells = create_planner("B").plan(free, (0, 0), (5, 15)).cells
    assert smooth(cells, free) == [(0, 0), (5, 15)]


def test_empty_path_and_unknown_mode():
    assert smooth([], np.zeros((1, 1), dtype=bool)) == []
    with pytest.raises(ValueError):
        smooth([(0, 0)], np.zeros((1, 1), dtype=bool), "best")
