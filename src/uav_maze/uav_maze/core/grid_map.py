"""Сітка зайнятості для планування: перетворення координат, розширення перешкод."""
import math
from typing import Iterator, Optional, Tuple

import numpy as np

Cell = Tuple[int, int]
FREE, OCCUPIED, UNKNOWN = 0, 100, -1


class GridMap:
    """Сітка data[row, col]; row відповідає осі y, col - осі x."""

    def __init__(self, data: np.ndarray, resolution: float, origin: Tuple[float, float]):
        if resolution <= 0.0:
            raise ValueError("resolution must be positive")
        self.data = data
        self.resolution = resolution
        self.origin = origin

    @classmethod
    def empty(cls, bounds: Tuple[float, float, float, float], resolution: float) -> "GridMap":
        """Невідома карта в межах (x_min, y_min, x_max, y_max)."""
        x_min, y_min, x_max, y_max = bounds
        shape = (round((y_max - y_min) / resolution), round((x_max - x_min) / resolution))
        return cls(np.full(shape, UNKNOWN, dtype=np.int8), resolution, (x_min, y_min))

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Формули (5), (6) методичних вказівок; повертає (row, col)."""
        return (math.floor((y - self.origin[1]) / self.resolution),
                math.floor((x - self.origin[0]) / self.resolution))

    def cell_to_world(self, cell: Cell) -> Tuple[float, float]:
        """Центр клітини у світових координатах."""
        return (self.origin[0] + (cell[1] + 0.5) * self.resolution,
                self.origin[1] + (cell[0] + 0.5) * self.resolution)

    def contains(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.data.shape[0] and 0 <= cell[1] < self.data.shape[1]

    def paste(self, other: "GridMap", occupied_threshold: int = 50) -> None:
        """Переносить відомі клітини іншої карти у цю (межі можуть не збігатися)."""
        rows, cols = np.nonzero(other.data != UNKNOWN)
        if rows.size == 0:
            return
        x = other.origin[0] + (cols + 0.5) * other.resolution
        y = other.origin[1] + (rows + 0.5) * other.resolution
        r = np.floor((y - self.origin[1]) / self.resolution).astype(int)
        c = np.floor((x - self.origin[0]) / self.resolution).astype(int)
        inside = (r >= 0) & (r < self.data.shape[0]) & (c >= 0) & (c < self.data.shape[1])
        values = np.where(other.data[rows, cols] >= occupied_threshold, OCCUPIED, FREE)
        self.data[r[inside], c[inside]] = values[inside]

    def occupied(self) -> np.ndarray:
        return self.data == OCCUPIED

    def inflated(self, margin: float) -> np.ndarray:
        """Маска клітин, ближчих до зайнятих за безпечний відступ margin."""
        source = self.occupied()
        result = source.copy()
        radius = int(math.floor(margin / self.resolution))
        limit = (margin / self.resolution) ** 2 + 1e-9
        rows, cols = source.shape
        for dr in range(-radius, radius + 1):
            span = int(math.floor(math.sqrt(max(0.0, limit - dr * dr))))
            for dc in range(-span, span + 1):
                r0, r1 = max(0, dr), min(rows, rows + dr)
                c0, c1 = max(0, dc), min(cols, cols + dc)
                result[r0:r1, c0:c1] |= source[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
        return result


def nearest_free(grid: GridMap, blocked: np.ndarray, point: Tuple[float, float],
                 max_shift: float) -> Optional[Cell]:
    """Вільна клітина з центром, найближчим до точки, або None.

    Клітина самої точки приймається завжди, якщо вона вільна; інші - лише
    коли зсув їхнього центра від точки не перевищує max_shift (м).
    """
    cell = grid.world_to_cell(*point)
    if not grid.contains(cell):
        return None
    if not blocked[cell]:
        return cell
    radius = int(math.ceil(max_shift / grid.resolution))
    best, best_shift = None, max_shift
    for row in range(max(0, cell[0] - radius), min(blocked.shape[0], cell[0] + radius + 1)):
        for col in range(max(0, cell[1] - radius), min(blocked.shape[1], cell[1] + radius + 1)):
            x, y = grid.cell_to_world((row, col))
            shift = math.hypot(x - point[0], y - point[1])
            if not blocked[row, col] and shift <= best_shift:
                best, best_shift = (row, col), shift
    return best


def line_cells(a: Cell, b: Cell) -> Iterator[Cell]:
    """Усі клітини, яких торкається відрізок між центрами a та b."""
    r, c = a
    dr, dc = abs(b[0] - r), abs(b[1] - c)
    sr, sc = (1 if b[0] > r else -1), (1 if b[1] > c else -1)
    ir = ic = 0
    yield r, c
    while ir < dr or ic < dc:
        decision = (1 + 2 * ic) * dr - (1 + 2 * ir) * dc
        if decision == 0:
            yield r + sr, c
            yield r, c + sc
            r, c, ir, ic = r + sr, c + sc, ir + 1, ic + 1
        elif decision < 0:
            c, ic = c + sc, ic + 1
        else:
            r, ir = r + sr, ir + 1
        yield r, c


def line_is_free(blocked: np.ndarray, a: Cell, b: Cell) -> bool:
    return not any(blocked[r, c] for r, c in line_cells(a, b))
