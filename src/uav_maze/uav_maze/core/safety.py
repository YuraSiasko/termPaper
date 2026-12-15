"""Правила безпеки: тайм-аути даних, критична відстань, фронтальна зупинка."""
import math
from dataclasses import dataclass, field
from typing import Dict, Optional, Sequence


@dataclass
class SafetyConfig:
    critical_distance: float = 0.25
    critical_count: int = 3
    data_timeout: Dict[str, float] = field(default_factory=lambda: {
        "odometry": 2.0, "scan": 2.0, "map": 30.0, "tf": 5.0})


class SafetyRules:
    """Накопичує час останніх даних і повертає причину аварійного завершення."""

    def __init__(self, config: SafetyConfig):
        self.config = config
        self._last_seen: Dict[str, float] = {}
        self._close_scans = 0

    def mark(self, source: str, now: float) -> None:
        self._last_seen[source] = now

    def missing(self) -> list:
        """Джерела, від яких ще не було жодних даних."""
        return [name for name in self.config.data_timeout if name not in self._last_seen]

    def add_distance(self, nearest: float) -> None:
        too_close = nearest < self.config.critical_distance
        self._close_scans = self._close_scans + 1 if too_close else 0

    def violation(self, now: float) -> Optional[str]:
        for name, limit in self.config.data_timeout.items():
            seen = self._last_seen.get(name)
            if seen is None:
                return f"no data: {name}"
            if now - seen > limit:
                return f"data timeout: {name} ({now - seen:.1f} s)"
        if self._close_scans >= self.config.critical_count:
            return "obstacle closer than critical distance"
        return None


def valid_ranges(ranges: Sequence[float], range_min: float, range_max: float) -> list:
    return [r for r in ranges if math.isfinite(r) and range_min <= r <= range_max]


def sector_minimum(ranges: Sequence[float], angle_min: float, angle_step: float,
                   heading: float, half_width: float, range_min: float) -> float:
    """Найменша відстань LiDAR у секторі навколо напрямку руху."""
    nearest = math.inf
    for index, value in enumerate(ranges):
        if not math.isfinite(value) or value < range_min:
            continue
        angle = angle_min + index * angle_step - heading
        if abs(math.atan2(math.sin(angle), math.cos(angle))) <= half_width:
            nearest = min(nearest, value)
    return nearest
