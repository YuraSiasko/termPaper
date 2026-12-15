"""Вибір випадкового місця динамічної перешкоди на шляху дрона."""
import random
from dataclasses import dataclass
from typing import Callable, Optional, Sequence

from .geometry import Point, distance, path_length, point_along
from .grid_map import OCCUPIED, GridMap
from .route_planning import clearance


@dataclass
class PlacementRules:
    size: float = 0.4
    min_ahead: float = 2.0
    max_ahead: float = 5.0
    goal_clearance: float = 1.2
    wall_gap: float = 0.1
    attempts: int = 60


def with_box(grid: GridMap, center: Point, size: float) -> GridMap:
    """Копія карти з доданою квадратною перешкодою."""
    data = grid.data.copy()
    low = grid.world_to_cell(center[0] - size / 2, center[1] - size / 2)
    high = grid.world_to_cell(center[0] + size / 2, center[1] + size / 2)
    data[max(0, low[0]):high[0] + 1, max(0, low[1]):high[1] + 1] = OCCUPIED
    return GridMap(data, grid.resolution, grid.origin)


def choose_position(grid: GridMap, drone: Point, path: Sequence[Point],
                    targets: Sequence[Point], rules: PlacementRules,
                    has_detour: Callable[[GridMap], bool],
                    rng: random.Random) -> Optional[Point]:
    """Випадкова точка шляху: не стіна, не дрон, не ціль і з обходом навколо."""
    farthest = min(rules.max_ahead, path_length(path))
    if farthest <= rules.min_ahead:
        return None
    half_diagonal = rules.size * 0.7072
    for _ in range(rules.attempts):
        point = point_along(path, rng.uniform(rules.min_ahead, farthest))
        if distance(point, drone) < rules.min_ahead * 0.75:
            continue
        if any(distance(point, target) < rules.goal_clearance for target in targets):
            continue
        if clearance(grid, point) < half_diagonal + rules.wall_gap:
            continue
        if has_detour(with_box(grid, point, rules.size)):
            return point
    return None
