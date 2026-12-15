import random
from pathlib import Path

import pytest

from uav_maze.core.geometry import distance
from uav_maze.core.placement import PlacementRules, choose_position, with_box
from uav_maze.core.planners import create_planner
from uav_maze.core.route_planning import RoutePlanner, RoutePlannerConfig, clearance
from uav_maze.core.routes import load_route, load_scenario

CONFIG = Path(__file__).resolve().parents[1] / "config"


def test_variant_route_uses_adjusted_waypoint():
    points, adjusted = load_route(str(CONFIG / "routes.yaml"), "R09")
    assert len(points) == 5 and points[0] == (4.6, 0.5)
    assert points[3] == adjusted[4] != (7.0, 0.8)


def test_route_errors(tmp_path):
    with pytest.raises(ValueError):
        load_route(str(CONFIG / "routes.yaml"), "R99")
    short = tmp_path / "routes.yaml"
    short.write_text("routes: {R01: {points: [[1, 1]]}}")
    with pytest.raises(ValueError):
        load_route(str(short), "R01")


def test_scenarios(tmp_path):
    assert load_scenario(str(CONFIG / "scenarios" / "base.yaml")) == {
        "static": [], "dynamic": None}
    full = load_scenario(str(CONFIG / "scenarios" / "obstacles.yaml"))
    assert full["static"] and full["dynamic"]["leg"] >= 1
    empty = tmp_path / "empty.yaml"
    empty.write_text("")
    assert load_scenario(str(empty))["static"] == []


def choose(grid, path, targets=((1.5, 9.5),), seed=1):
    router = RoutePlanner(create_planner("C"), RoutePlannerConfig(0.5))
    return choose_position(
        grid, path[0], path, targets, PlacementRules(),
        lambda changed: router.build(changed, path[0], path[-1]).found, random.Random(seed))


def test_random_position_satisfies_rules(wall_grid):
    path = [(1.5, 0.5), (1.5, 9.5)]
    chosen = {choose(wall_grid, path, seed=seed) for seed in range(10)}
    assert len(chosen) > 5
    for point in chosen:
        assert point[0] == 1.5
        assert distance(point, path[0]) >= 1.5 and distance(point, path[-1]) >= 1.2
        assert clearance(wall_grid, point) > 0.3
        assert wall_grid.occupied().sum() < with_box(wall_grid, point, 0.4).occupied().sum()


def test_no_position_near_wall_goal_or_on_short_path(wall_grid):
    assert choose(wall_grid, [(1.5, 0.5), (1.5, 2.0)]) is None
    assert choose(wall_grid, [(5.0, 0.5), (5.0, 6.5)]) is None
    assert choose(wall_grid, [(1.5, 0.5), (1.5, 4.5)], targets=((1.5, 3.0),)) is None


def test_fully_blocking_position_is_rejected(wall_grid):
    path = [(1.5, 0.5), (1.5, 9.5)]
    point = choose_position(wall_grid, path[0], path, (), PlacementRules(),
                            lambda changed: False, random.Random(1))
    assert point is None
