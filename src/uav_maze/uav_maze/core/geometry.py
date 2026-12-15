"""Геометрія маршруту: відстані, довжини, похибка, проєкція на ламану."""
import math
from typing import List, NamedTuple, Sequence, Tuple

Point = Tuple[float, float]


def distance(a: Point, b: Point) -> float:
    """Евклідова відстань; вона ж похибка точки за формулою (8)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def absolute_targets(start: Point, deltas: Sequence[Point]) -> List[Point]:
    """Абсолютні цілі за формулами (3), (4): target = start - delta."""
    return [(start[0] - dx, start[1] - dy) for dx, dy in deltas]


def path_length(path: Sequence[Point]) -> float:
    return sum(distance(a, b) for a, b in zip(path, path[1:]))


def count_turns(path: Sequence[Point], min_angle: float = math.radians(1.0)) -> int:
    """Кількість змін напрямку між послідовними сегментами."""
    return sum(1 for angle in turn_angles(path) if angle > min_angle)


def turn_angles(path: Sequence[Point]) -> List[float]:
    """Кути повороту (рад) у внутрішніх точках ламаної."""
    angles = []
    for a, b, c in zip(path, path[1:], path[2:]):
        before = math.atan2(b[1] - a[1], b[0] - a[0])
        after = math.atan2(c[1] - b[1], c[0] - b[0])
        angles.append(abs(wrap_angle(after - before)))
    return angles


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class Projection(NamedTuple):
    """Проєкція точки на ламану."""

    segment: int
    point: Point
    offset: float


def project_on_path(position: Point, path: Sequence[Point], first_segment: int = 0) -> Projection:
    """Найближча точка ламаної, починаючи із сегмента first_segment."""
    best = None
    for index in range(first_segment, len(path) - 1):
        a, b = path[index], path[index + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        norm = dx * dx + dy * dy
        t = 0.0
        if norm > 0.0:
            t = ((position[0] - a[0]) * dx + (position[1] - a[1]) * dy) / norm
            t = min(1.0, max(0.0, t))
        point = (a[0] + t * dx, a[1] + t * dy)
        offset = distance(position, point)
        if best is None or offset < best.offset:
            best = Projection(index, point, offset)
    if best is None:
        raise ValueError("path must contain at least one segment")
    return best


def remaining_path(position: Point, path: Sequence[Point], first_segment: int = 0) -> List[Point]:
    """Частина ламаної попереду проєкції поточної позиції."""
    projection = project_on_path(position, path, first_segment)
    return [projection.point, *path[projection.segment + 1:]]


def point_along(path: Sequence[Point], travel: float) -> Point:
    """Точка на відстані travel від початку ламаної."""
    for a, b in zip(path, path[1:]):
        length = distance(a, b)
        if travel <= length and length > 0.0:
            k = travel / length
            return a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1])
        travel -= length
    return path[-1]
