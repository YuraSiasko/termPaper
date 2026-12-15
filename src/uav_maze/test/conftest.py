import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from uav_maze.core.grid_map import FREE, OCCUPIED, GridMap  # noqa: E402


@pytest.fixture
def wall_grid():
    """Поле 10 x 10 м зі стіною x = 5 м від y = 0 до y = 7 м."""
    data = np.full((100, 100), FREE, dtype=np.int8)
    data[:70, 50] = OCCUPIED
    return GridMap(data, 0.1, (0.0, 0.0))
