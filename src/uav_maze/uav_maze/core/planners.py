"""Планувальники шляху на сітці: A*, Weighted A*, Dijkstra зі спільним інтерфейсом."""
import heapq
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional

import numpy as np

from .grid_map import Cell

SQRT2 = math.sqrt(2.0)
ORTHOGONAL = ((0, 1), (1, 0), (0, -1), (-1, 0))
DIAGONAL = ((1, 1), (1, -1), (-1, 1), (-1, -1))


def manhattan(dr: int, dc: int) -> float:
    return float(dr + dc)


def octile(dr: int, dc: int) -> float:
    """Діагональна евристика: точна відстань на порожній 8-зв'язній сітці."""
    return max(dr, dc) + (SQRT2 - 1.0) * min(dr, dc)


def zero(dr: int, dc: int) -> float:
    return 0.0


@dataclass
class PlanResult:
    """Результат пошуку разом із показниками експерименту."""

    cells: List[Cell] = field(default_factory=list)
    expanded: int = 0
    cost: float = math.inf

    @property
    def found(self) -> bool:
        return bool(self.cells)

    @property
    def straight_moves(self) -> int:
        return sum(1 for a, b in zip(self.cells, self.cells[1:]) if a[0] == b[0] or a[1] == b[1])

    @property
    def diagonal_moves(self) -> int:
        return max(0, len(self.cells) - 1) - self.straight_moves


class Planner(ABC):
    """Інтерфейс планувальника; вузол ROS 2 залежить лише від нього."""

    @abstractmethod
    def plan(self, blocked: np.ndarray, start: Cell, goal: Cell,
             unknown: Optional[np.ndarray] = None) -> PlanResult:
        """Шукає шлях між клітинами, оминаючи blocked."""


class GridSearchPlanner(Planner):
    """Пошук f(n) = g(n) + w * h(n) на 4- або 8-зв'язній сітці."""

    def __init__(self, heuristic: Callable[[int, int], float], neighbours: int,
                 weight: float, unknown_cost: float = 2.0):
        if neighbours not in (4, 8):
            raise ValueError("neighbours must be 4 or 8")
        if weight < 0.0 or unknown_cost < 1.0:
            raise ValueError("weight must be >= 0 and unknown_cost >= 1")
        self.heuristic = heuristic
        self.neighbours = neighbours
        self.weight = weight
        self.unknown_cost = unknown_cost

    def plan(self, blocked, start, goal, unknown=None):
        rows, cols = blocked.shape
        for cell in (start, goal):
            if not (0 <= cell[0] < rows and 0 <= cell[1] < cols) or blocked[cell]:
                return PlanResult()
        # Рамка із зайнятих клітин прибирає перевірку меж у внутрішньому циклі.
        width = cols + 2
        walls = np.pad(blocked, 1, constant_values=True).ravel().tolist()
        if unknown is None:
            factor = None
        else:
            factor = np.where(np.pad(unknown, 1), self.unknown_cost, 1.0).ravel().tolist()
        source = (start[0] + 1) * width + start[1] + 1
        target = (goal[0] + 1) * width + goal[1] + 1
        goal_row, goal_col = goal[0] + 1, goal[1] + 1

        moves = [(dr * width + dc, 1.0, 0, 0) for dr, dc in ORTHOGONAL]
        if self.neighbours == 8:
            moves += [(dr * width + dc, SQRT2, dr * width, dc) for dr, dc in DIAGONAL]

        cost: Dict[int, float] = {source: 0.0}
        parent = {source: source}
        closed = set()
        queue = [(0.0, 0, source)]
        order = 0
        while queue:
            _, _, node = heapq.heappop(queue)
            if node in closed:
                continue
            closed.add(node)
            if node == target:
                return PlanResult(self._restore(parent, node, width), len(closed), cost[node])
            for step, length, side_a, side_b in moves:
                nxt = node + step
                if walls[nxt] or nxt in closed:
                    continue
                # Діагональ крізь кут перешкоди заборонена.
                if side_a and (walls[node + side_a] or walls[node + side_b]):
                    continue
                new_cost = cost[node] + length * (factor[nxt] if factor else 1.0)
                if new_cost < cost.get(nxt, math.inf):
                    cost[nxt] = new_cost
                    parent[nxt] = node
                    h = self.heuristic(abs(nxt // width - goal_row), abs(nxt % width - goal_col))
                    order += 1
                    heapq.heappush(queue, (new_cost + self.weight * h, order, nxt))
        return PlanResult(expanded=len(closed))

    @staticmethod
    def _restore(parent: Dict[int, int], node: int, width: int) -> List[Cell]:
        cells = []
        while True:
            cells.append((node // width - 1, node % width - 1))
            if parent[node] == node:
                return cells[::-1]
            node = parent[node]


# Коди алгоритмів з додатка В: евристика, сусіди, вага.
ALGORITHMS = {
    "A": (manhattan, 4, 1.0),
    "B": (octile, 8, 1.0),
    "C": (octile, 8, 1.5),
    "D": (zero, 8, 0.0),
}


def create_planner(code: str, unknown_cost: float = 2.0) -> Planner:
    """Створює планувальник за кодом індивідуального завдання."""
    try:
        heuristic, neighbours, weight = ALGORITHMS[code]
    except KeyError:
        raise ValueError(f"unknown algorithm code: {code}") from None
    return GridSearchPlanner(heuristic, neighbours, weight, unknown_cost)
