import math

import numpy as np
import pytest

from uav_maze.core.geometry import distance
from uav_maze.core.grid_map import GridMap
from uav_maze.core.placement import with_box
from uav_maze.core.planners import create_planner
from uav_maze.core.route_planning import RoutePlanner, RoutePlannerConfig, clearance


def planner(margin=0.5, **options):
    return RoutePlanner(create_planner("C"), RoutePlannerConfig(margin, **options))


@pytest.mark.parametrize("margin", [0.4, 0.5, 0.6])
def test_route_keeps_margin(margin, wall_grid):
    route = planner(margin).build(wall_grid, (1.0, 1.0), (9.0, 1.0))
    assert route.found and route.turns >= 1 and route.expanded > 0 and route.planning_ms > 0
    assert route.points[0] == (1.0, 1.0)
    for a, b in zip(route.points, route.points[1:]):
        for k in np.linspace(0, 1, 50):
            point = (a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]))
            assert clearance(wall_grid, point) > margin - 0.11


def test_larger_margin_gives_longer_route(wall_grid):
    lengths = [planner(m).build(wall_grid, (1.0, 1.0), (9.0, 1.0)).length for m in (0.4, 0.6)]
    assert lengths[0] < lengths[1]


def test_goal_inside_margin_is_snapped_only_within_limit(wall_grid):
    goal = (4.6, 3.0)
    route = planner(goal_snap=0.18).build(wall_grid, (1.0, 3.0), goal)
    assert route.found and 0 < distance(route.points[-1], goal) <= 0.2
    assert not planner(goal_snap=0.05).build(wall_grid, (1.0, 3.0), (4.8, 3.0)).found


def test_start_inside_margin_escapes(wall_grid):
    route = planner().build(wall_grid, (4.65, 3.0), (1.0, 3.0))
    assert route.found and route.points[0] == (4.65, 3.0)


def test_start_outside_map(wall_grid):
    assert not planner().build(wall_grid, (50.0, 3.0), (1.0, 3.0)).found


def test_new_obstacle_invalidates_path_and_detour_is_clear(wall_grid):
    router = planner()
    path = router.build(wall_grid, (1.0, 2.0), (1.0, 8.0)).points
    assert router.is_clear(wall_grid, path)
    changed = with_box(wall_grid, (1.5, 5.0), 0.4)
    blocked_path = [(1.5, 2.0), (1.5, 8.0)]
    assert not router.is_clear(changed, blocked_path)
    detour = router.build(changed, (1.5, 2.0), (1.5, 8.0))
    assert detour.found and router.is_clear(changed, detour.points)


def test_small_map_noise_does_not_invalidate_path(wall_grid):
    router = planner()
    assert router.is_clear(wall_grid, [(4.5, 1.0), (4.5, 5.0)])


def test_blocked_goal_is_not_clear(wall_grid):
    assert not planner().is_clear(wall_grid, [(1.0, 1.0), (5.0, 1.0)])


def test_margin_below_limit_is_rejected():
    with pytest.raises(ValueError):
        RoutePlannerConfig(safety_margin=0.2)


def test_clearance_of_empty_map():
    assert clearance(GridMap(np.zeros((5, 5)), 0.1, (0, 0)), (0.2, 0.2)) == math.inf
