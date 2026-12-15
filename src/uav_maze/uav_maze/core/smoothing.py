"""Скорочення шляху планувальника з перевіркою прямої видимості."""
from typing import List, Sequence

import numpy as np

from .grid_map import Cell, line_is_free

MODES = ("off", "single", "until_stable")


def remove_collinear(cells: Sequence[Cell]) -> List[Cell]:
    """Видаляє проміжні клітини, що лежать на одній прямій."""
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    for previous, current, following in zip(cells, cells[1:], cells[2:]):
        before = (current[0] - previous[0], current[1] - previous[1])
        after = (following[0] - current[0], following[1] - current[1])
        if before[0] * after[1] != before[1] * after[0]:
            result.append(current)
    result.append(cells[-1])
    return result


def shortcut_pass(cells: Sequence[Cell], blocked: np.ndarray) -> List[Cell]:
    """Один прохід: видаляє точку, якщо її сусіди бачать одна одну."""
    result = [cells[0]]
    for index in range(1, len(cells) - 1):
        if not line_is_free(blocked, result[-1], cells[index + 1]):
            result.append(cells[index])
    if len(cells) > 1:
        result.append(cells[-1])
    return result


def smooth(cells: Sequence[Cell], blocked: np.ndarray, mode: str = "until_stable") -> List[Cell]:
    """Згладжування: off, single (одна ітерація) або until_stable."""
    if mode not in MODES:
        raise ValueError(f"unknown smoothing mode: {mode}")
    if not cells:
        return []
    current = remove_collinear(cells)
    while mode != "off":
        shorter = remove_collinear(shortcut_pass(current, blocked))
        if len(shorter) == len(current) or mode == "single":
            return shorter
        current = shorter
    return current
