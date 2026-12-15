"""Повний цикл планування: розширення карти, пошук, згладжування, перевірка."""
import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

import numpy as np

from .geometry import Point, count_turns, distance, path_length
from .grid_map import UNKNOWN, GridMap, line_is_free, nearest_free
from .planners import Planner
from .smoothing import smooth


@dataclass
class Route:
    """Готовий маршрут до цілі та показники для журналу."""

    points: List[Point] = field(default_factory=list)
    expanded: int = 0
    planning_ms: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0

    @property
    def found(self) -> bool:
        return len(self.points) > 1

    @property
    def length(self) -> float:
        return path_length(self.points)

    @property
    def turns(self) -> int:
        return count_turns(self.points)


@dataclass
class RoutePlannerConfig:
    safety_margin: float = 0.5
    smoothing: str = "until_stable"
    goal_snap: float = 0.15
    escape_radius: float = 0.6
    recheck_slack: float = 0.1
    hard_margin: float = 0.3

    def __post_init__(self):
        if self.safety_margin < self.hard_margin:
            raise ValueError(f"safety_margin must be >= {self.hard_margin} m")


class RoutePlanner:
    """Будує безпечний маршрут і перевіряє, чи він досі вільний."""

    def __init__(self, planner: Planner, config: RoutePlannerConfig):
        self._planner = planner
        self.config = config

    def build(self, grid: GridMap, start: Point, goal: Point) -> Route:
        began = time.perf_counter()
        blocked = grid.inflated(self.config.safety_margin)
        start_cell = self._free_cell(grid, blocked, start, self.config.escape_radius)
        goal_cell = self._free_cell(grid, blocked, goal, self.config.goal_snap)
        if start_cell is None or goal_cell is None:
            return Route(planning_ms=_elapsed_ms(began))
        result = self._planner.plan(blocked, start_cell, goal_cell, grid.data == UNKNOWN)
        points: List[Point] = []
        if result.found:
            cells = smooth(result.cells, blocked, self.config.smoothing)
            points = [grid.cell_to_world(cell) for cell in cells]
            if goal_cell == grid.world_to_cell(*goal):
                points[-1] = goal
            if distance(start, points[0]) > grid.resolution:
                points.insert(0, start)
            else:
                points[0] = start
            if len(points) == 1:
                points.append(goal)
        return Route(points, result.expanded, _elapsed_ms(began),
                     result.straight_moves, result.diagonal_moves)

    def is_clear(self, grid: GridMap, path: Sequence[Point],
                 blocked: Optional[np.ndarray] = None) -> bool:
        """Чи вільний залишок шляху. Відступ зменшено на похибку карти."""
        if blocked is None:
            blocked = self.recheck_mask(grid)
        cells = [grid.world_to_cell(*point) for point in path]
        # Початок шляху може лежати в зоні відступу, з якої дрон саме виходить.
        free_start = next((i for i, c in enumerate(cells) if not blocked[c]), len(cells) - 1)
        return all(line_is_free(blocked, a, b)
                   for a, b in zip(cells[free_start:], cells[free_start + 1:])) \
            and not blocked[cells[-1]]

    def recheck_mask(self, grid: GridMap) -> np.ndarray:
        margin = max(self.config.hard_margin,
                     self.config.safety_margin - self.config.recheck_slack)
        return grid.inflated(margin)

    @staticmethod
    def _free_cell(grid, blocked, point, radius):
        cell = grid.world_to_cell(*point)
        if not grid.contains(cell):
            return None
        return nearest_free(blocked, cell, radius / grid.resolution)


def _elapsed_ms(began: float) -> float:
    return (time.perf_counter() - began) * 1000.0


def clearance(grid: GridMap, point: Point) -> float:
    """Відстань від точки до найближчої зайнятої клітини, м."""
    rows, cols = np.nonzero(grid.occupied())
    if rows.size == 0:
        return math.inf
    xs = grid.origin[0] + (cols + 0.5) * grid.resolution
    ys = grid.origin[1] + (rows + 0.5) * grid.resolution
    return float(np.min(np.hypot(xs - point[0], ys - point[1])))
