"""Точна геометрія стін світу maze.sdf (ardupilot_gz) для графіків і перевірок."""
import numpy as np

# Осьові лінії стін (x1, y1, x2, y2), м; товщина 0,2 м.
WALLS = [
    (-10, -10, -10, 10), (-10, -10, 10, -10), (10, -10, 10, 7), (-10, 10, 10, 10),
    (-7, -7, 10, -7), (-7, -7, -7, 7), (-4, -4, 10, -4), (-4, -4, -4, 4),
    (-1, -1, 10, -1), (-1, -1, -1, 7), (-4, 7, -4, 10), (-1, 4, 1, 4),
    (2, 7, 10, 7), (5, 2, 5, 7),
]
THICKNESS = 0.2


def rectangles():
    """Прямокутники стін (x_min, y_min, width, height)."""
    half = THICKNESS / 2
    for x1, y1, x2, y2 in WALLS:
        if x1 == x2:
            yield x1 - half, y1, THICKNESS, y2 - y1
        else:
            yield x1, y1 - half, x2 - x1, THICKNESS


def distance_to_walls(x, y):
    """Відстань від точки до поверхні найближчої стіни."""
    best = np.inf
    for left, bottom, width, height in rectangles():
        dx = max(left - x, 0.0, x - left - width)
        dy = max(bottom - y, 0.0, y - bottom - height)
        best = min(best, float(np.hypot(dx, dy)))
    return best
