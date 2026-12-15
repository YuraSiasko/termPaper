"""Показники місії з таблиці 7 методичних вказівок."""
import math
from dataclasses import asdict, dataclass, field
from typing import List, Optional

from .geometry import Point, distance


@dataclass
class MissionMetrics:
    planned_length: float = 0.0
    travelled: float = 0.0
    planning_ms: List[float] = field(default_factory=list)
    expanded: List[int] = field(default_factory=list)
    replans: int = 0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turns: int = 0
    min_distance: float = math.inf
    waypoint_errors: List[float] = field(default_factory=list)
    started_at: Optional[float] = None
    finished_at: Optional[float] = None
    success: bool = False
    _previous: Optional[Point] = None

    def add_position(self, position: Point) -> None:
        if self._previous is not None:
            self.travelled += distance(self._previous, position)
        self._previous = position

    def add_plan(self, stats: dict) -> None:
        """Перший шлях до точки входить у планову довжину, наступні - перебудови."""
        self.planning_ms.append(stats["planning_ms"])
        self.expanded.append(stats["expanded"])
        if stats["replan"]:
            self.replans += 1
            return
        self.planned_length += stats["length"]
        self.straight_moves += stats["straight_moves"]
        self.diagonal_moves += stats["diagonal_moves"]
        self.turns += stats["turns"]

    def add_range(self, nearest: float) -> None:
        self.min_distance = min(self.min_distance, nearest)

    @property
    def duration(self) -> float:
        if self.started_at is None or self.finished_at is None:
            return math.nan
        return self.finished_at - self.started_at

    def summary(self) -> dict:
        data = {k: v for k, v in asdict(self).items() if not k.startswith("_")}
        data["duration"] = self.duration
        data["planning_ms_total"] = sum(self.planning_ms)
        data["planning_ms_mean"] = sum(self.planning_ms) / max(1, len(self.planning_ms))
        data["expanded_total"] = sum(self.expanded)
        data["max_waypoint_error"] = max(self.waypoint_errors, default=math.nan)
        return data
