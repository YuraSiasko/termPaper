"""Логіка місії без ROS: черга контрольних точок і критерій досягнення."""
from dataclasses import dataclass, field
from enum import Enum, auto
from typing import List, Optional, Sequence

from .geometry import Point, distance


class MissionState(Enum):
    WAITING_FOR_SYSTEM = auto()
    PREARM_CHECK = auto()
    SETTING_GUIDED = auto()
    ARMING = auto()
    TAKING_OFF = auto()
    HOVERING = auto()
    NAVIGATING = auto()
    HOLDING = auto()
    LANDING = auto()
    WAITING_FOR_LANDING = auto()
    FINISHED = auto()
    ERROR = auto()


@dataclass
class WaypointTracker:
    """Послідовність цілей; точка досягнута після утримання в допуску."""

    targets: Sequence[Point]
    tolerance: float = 0.20
    settle_time: float = 1.5
    errors: List[float] = field(default_factory=list)
    _inside_since: Optional[float] = None

    @property
    def index(self) -> int:
        return len(self.errors)

    @property
    def done(self) -> bool:
        return self.index >= len(self.targets)

    @property
    def current(self) -> Optional[Point]:
        return None if self.done else self.targets[self.index]

    def update(self, position: Point, now: float) -> bool:
        """Повертає True, коли поточну точку щойно зафіксовано."""
        if self.done:
            return False
        error = distance(position, self.current)
        if error > self.tolerance:
            self._inside_since = None
            return False
        if self._inside_since is None:
            self._inside_since = now
        if now - self._inside_since < self.settle_time:
            return False
        self.errors.append(error)
        self._inside_since = None
        return True
