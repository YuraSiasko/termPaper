import math

import numpy as np
import pytest

from uav_maze.core.planners import ALGORITHMS, GridSearchPlanner, create_planner, octile, zero


@pytest.mark.parametrize("code", sorted(ALGORITHMS))
def test_every_algorithm_goes_around_wall(code, wall_grid):
    blocked = wall_grid.occupied()
    result = create_planner(code).plan(blocked, (10, 10), (10, 90))
    assert result.found and result.cells[0] == (10, 10) and result.cells[-1] == (10, 90)
    assert not any(blocked[cell] for cell in result.cells)
    assert max(row for row, _ in result.cells) >= 70


def test_optimal_costs_on_empty_grid():
    empty = np.zeros((30, 30), dtype=bool)
    assert create_planner("A").plan(empty, (0, 0), (10, 20)).cost == 30.0
    expected = 10 + 10 * math.sqrt(2)
    for code in "BD":
        assert create_planner(code).plan(empty, (0, 0), (10, 20)).cost == pytest.approx(expected)


def test_weighted_astar_expands_less_and_cost_is_bounded(wall_grid):
    blocked = wall_grid.occupied()
    optimal = create_planner("B").plan(blocked, (10, 10), (10, 90))
    weighted = create_planner("C").plan(blocked, (10, 10), (10, 90))
    dijkstra = create_planner("D").plan(blocked, (10, 10), (10, 90))
    assert weighted.expanded < optimal.expanded < dijkstra.expanded
    assert optimal.cost <= weighted.cost <= 1.5 * optimal.cost
    assert dijkstra.cost == pytest.approx(optimal.cost)


def test_move_counters():
    empty = np.zeros((10, 10), dtype=bool)
    result = create_planner("B").plan(empty, (0, 0), (3, 7))
    assert (result.diagonal_moves, result.straight_moves) == (3, 4)
    result = create_planner("A").plan(empty, (0, 0), (3, 7))
    assert (result.diagonal_moves, result.straight_moves) == (0, 10)


def test_diagonal_through_corner_is_forbidden():
    blocked = np.zeros((2, 2), dtype=bool)
    blocked[0, 1] = True
    result = create_planner("C").plan(blocked, (0, 0), (1, 1))
    assert result.cells == [(0, 0), (1, 0), (1, 1)]
    blocked[1, 0] = True
    assert not create_planner("C").plan(blocked, (0, 0), (1, 1)).found


def test_unreachable_blocked_and_outside_goals():
    blocked = np.zeros((10, 10), dtype=bool)
    blocked[:, 5] = True
    planner = create_planner("C")
    closed = planner.plan(blocked, (0, 0), (0, 9))
    assert not closed.found and closed.expanded == 50
    assert not planner.plan(blocked, (0, 0), (0, 5)).found
    assert not planner.plan(blocked, (0, 0), (0, 10)).found


def test_start_equals_goal():
    result = create_planner("C").plan(np.zeros((3, 3), dtype=bool), (1, 1), (1, 1))
    assert result.cells == [(1, 1)] and result.diagonal_moves == 0


def test_unknown_cells_are_avoided_when_detour_is_cheaper():
    blocked = np.zeros((9, 9), dtype=bool)
    unknown = np.zeros((9, 9), dtype=bool)
    unknown[2:7, 4] = True
    planner = GridSearchPlanner(octile, 8, 1.0, unknown_cost=10.0)
    cells = planner.plan(blocked, (4, 0), (4, 8), unknown).cells
    assert not any(unknown[cell] for cell in cells)


def test_invalid_configuration():
    with pytest.raises(ValueError):
        GridSearchPlanner(zero, 6, 1.0)
    with pytest.raises(ValueError):
        GridSearchPlanner(zero, 8, -1.0)
    with pytest.raises(ValueError):
        create_planner("Z")
