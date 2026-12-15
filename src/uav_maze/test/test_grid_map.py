import numpy as np
import pytest

from uav_maze.core.grid_map import (FREE, OCCUPIED, UNKNOWN, GridMap, line_cells, line_is_free,
                                    nearest_free)


def test_world_cell_round_trip():
    grid = GridMap.empty((-11.0, -11.0, 11.0, 11.0), 0.05)
    cell = grid.world_to_cell(-4.62, -0.51)
    assert grid.cell_to_world(cell) == pytest.approx((-4.625, -0.525), abs=0.026)
    assert grid.contains(cell) and not grid.contains((-1, 0))


def test_resolution_must_be_positive():
    with pytest.raises(ValueError):
        GridMap(np.zeros((2, 2)), 0.0, (0, 0))


def test_paste_shifts_and_clips_other_map():
    grid = GridMap.empty((0.0, 0.0, 1.0, 1.0), 0.1)
    other = GridMap(np.array([[100, 0, -1]], dtype=np.int8), 0.1, (0.8, 0.5))
    grid.paste(other)
    assert grid.data[5, 8] == OCCUPIED and grid.data[5, 9] == FREE
    assert np.count_nonzero(grid.data != UNKNOWN) == 2


def test_paste_of_unknown_map_changes_nothing():
    grid = GridMap.empty((0.0, 0.0, 1.0, 1.0), 0.1)
    grid.paste(GridMap.empty((0.0, 0.0, 1.0, 1.0), 0.1))
    assert np.all(grid.data == UNKNOWN)


def test_inflation_is_a_disc_of_margin_radius():
    data = np.zeros((21, 21), dtype=np.int8)
    data[10, 10] = OCCUPIED
    mask = GridMap(data, 0.1, (0, 0)).inflated(0.5)
    assert mask[10, 15] and not mask[10, 16]
    assert mask[13, 14] and not mask[14, 14]


def test_inflation_at_border_does_not_wrap():
    data = np.zeros((10, 10), dtype=np.int8)
    data[0, 0] = OCCUPIED
    mask = GridMap(data, 0.1, (0, 0)).inflated(0.2)
    assert mask[0, 2] and not mask[9, 9]


def test_nearest_free():
    grid = GridMap(np.zeros((5, 5), dtype=np.int8), 0.1, (0.0, 0.0))
    blocked = np.ones((5, 5), dtype=bool)
    assert nearest_free(grid, blocked, (0.25, 0.25), 0.2) is None
    blocked[2, 4] = False
    assert nearest_free(grid, blocked, (0.26, 0.25), 0.2) == (2, 4)
    assert nearest_free(grid, blocked, (0.25, 0.25), 0.1) is None
    assert nearest_free(grid, blocked, (0.49, 0.21), 0.0) == (2, 4)
    assert nearest_free(grid, blocked, (0.6, 0.2), 1.0) is None


def test_diagonal_line_touches_corner_cells():
    assert set(line_cells((0, 0), (1, 1))) == {(0, 0), (0, 1), (1, 0), (1, 1)}
    blocked = np.zeros((3, 3), dtype=bool)
    blocked[0, 1] = True
    assert not line_is_free(blocked, (0, 0), (2, 2))
    assert line_is_free(blocked, (1, 0), (2, 2))
