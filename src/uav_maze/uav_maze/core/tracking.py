"""Закон руху вздовж ламаної: швидкість, корекція бокового відхилення."""
import math
from dataclasses import dataclass
from typing import Sequence, Tuple

from .geometry import Point, distance, project_on_path, turn_angles


@dataclass
class TrackerConfig:
    max_speed: float = 0.5
    min_speed: float = 0.10
    approach_gain: float = 0.5
    corner_speed: float = 0.15
    corner_angle: float = math.radians(15.0)
    cross_gain: float = 0.8
    max_acceleration: float = 0.4


class PathTracker:
    """Обчислює команду швидкості для проходження шляху."""

    def __init__(self, config: TrackerConfig):
        self.config = config
        self.set_path(())

    @property
    def active(self) -> bool:
        return len(self._path) > 1

    @property
    def segment(self) -> int:
        return self._segment

    def set_path(self, path: Sequence[Point]) -> None:
        self._path = list(path)
        self._segment = 0
        self._speed = 0.0

    def clear(self) -> None:
        self.set_path(())

    def command(self, position: Point, dt: float) -> Tuple[float, float]:
        """Вектор швидкості (vx, vy), модуль не перевищує max_speed."""
        if not self.active:
            return 0.0, 0.0
        cfg = self.config
        self._advance(position)
        a, b = self._path[self._segment], self._path[self._segment + 1]
        projection = project_on_path(position, [a, b])
        left = distance(projection.point, b)
        last = self._segment == len(self._path) - 2
        self._speed = min(self._target_speed(left, last),
                          self._speed + cfg.max_acceleration * dt)
        if last and left < 0.15:
            # Біля цілі рух прямо в точку, швидкість спадає до нуля.
            vx = cfg.approach_gain * (b[0] - position[0])
            vy = cfg.approach_gain * (b[1] - position[1])
        else:
            length = max(distance(a, b), 1e-6)
            vx = self._speed * (b[0] - a[0]) / length
            vy = self._speed * (b[1] - a[1]) / length
            vx += cfg.cross_gain * (projection.point[0] - position[0])
            vy += cfg.cross_gain * (projection.point[1] - position[1])
        return limit_vector(vx, vy, cfg.max_speed)

    def _advance(self, position: Point) -> None:
        """Перемикає сегмент, коли дрон підійшов до його кінця."""
        while self._segment < len(self._path) - 2:
            a, b = self._path[self._segment], self._path[self._segment + 1]
            if distance(project_on_path(position, [a, b]).point, b) > 0.08:
                return
            self._segment += 1

    def _target_speed(self, left: float, last: bool) -> float:
        cfg = self.config
        if last:
            return max(cfg.min_speed, min(cfg.max_speed, cfg.approach_gain * left))
        angle = turn_angles(self._path[self._segment:self._segment + 3])[0]
        if angle < cfg.corner_angle:
            return cfg.max_speed
        return min(cfg.max_speed, cfg.corner_speed + cfg.approach_gain * left)


def limit_vector(x: float, y: float, limit: float) -> Tuple[float, float]:
    norm = math.hypot(x, y)
    if norm <= limit or norm == 0.0:
        return x, y
    return x * limit / norm, y * limit / norm
