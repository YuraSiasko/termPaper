"""Шар свіжих перешкод за LiDAR: реагує швидше, ніж накопичувальна карта SLAM."""
import math

import numpy as np

from .grid_map import GridMap


class ObstacleLayer:
    """Лічильник влучань променів; клітина зайнята після min_hits сканів."""

    def __init__(self, grid: GridMap, min_hits: int = 3, max_hits: int = 10,
                 max_range: float = 8.0, clear_gap: float = 0.3):
        self._grid = grid
        self._hits = np.zeros(grid.data.shape, dtype=np.int16)
        self.min_hits = min_hits
        self.max_hits = max_hits
        self.max_range = max_range
        self.clear_gap = clear_gap

    def update(self, pose, ranges, angle_min: float, angle_step: float,
               range_min: float) -> None:
        """Додає скан, отриманий у позі (x, y, yaw)."""
        x, y, yaw = pose
        ranges = np.asarray(ranges, dtype=float)
        ranges = np.where(np.isnan(ranges), 0.0, ranges)
        self._clear_seen_through(x, y, yaw, ranges, angle_min, angle_step, range_min)
        valid = (ranges >= range_min) & (ranges <= self.max_range)
        angles = yaw + angle_min + np.nonzero(valid)[0] * angle_step
        r, c = self._cells(x + ranges[valid] * np.cos(angles), y + ranges[valid] * np.sin(angles))
        cells = np.unique(np.stack([r, c]), axis=1)
        self._hits[cells[0], cells[1]] = np.minimum(
            self._hits[cells[0], cells[1]] + 1, self.max_hits)

    def occupied(self) -> np.ndarray:
        return self._hits >= self.min_hits

    def _cells(self, xs, ys):
        res, (ox, oy) = self._grid.resolution, self._grid.origin
        r = np.floor((ys - oy) / res).astype(int)
        c = np.floor((xs - ox) / res).astype(int)
        inside = (r >= 0) & (r < self._hits.shape[0]) & (c >= 0) & (c < self._hits.shape[1])
        return r[inside], c[inside]

    def _clear_seen_through(self, x, y, yaw, ranges, angle_min, angle_step, range_min):
        """Зменшує лічильник клітин, крізь які промінь пройшов далі."""
        rows, cols = np.nonzero(self._hits)
        if rows.size == 0:
            return
        res, (ox, oy) = self._grid.resolution, self._grid.origin
        dx = ox + (cols + 0.5) * res - x
        dy = oy + (rows + 0.5) * res - y
        dist = np.hypot(dx, dy)
        bearing = (np.arctan2(dy, dx) - yaw - angle_min) % (2.0 * math.pi)
        beam = np.round(bearing / angle_step).astype(int) % len(ranges)
        # Три сусідні промені мають пройти далі: захист від ковзних кутів.
        nearest = np.minimum(np.minimum(ranges[beam], ranges[beam - 1]),
                             ranges[(beam + 1) % len(ranges)])
        seen = (dist < self.max_range) & (nearest > dist + self.clear_gap) & (nearest > range_min)
        self._hits[rows[seen], cols[seen]] = np.maximum(self._hits[rows[seen], cols[seen]] - 1, 0)
