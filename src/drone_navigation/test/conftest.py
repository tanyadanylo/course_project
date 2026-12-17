"""Shared fixtures; makes the package importable without colcon."""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from drone_navigation.core.grid_map import FREE  # noqa: E402
from drone_navigation.core.grid_map import GridMap  # noqa: E402
from drone_navigation.core.grid_map import OCCUPIED  # noqa: E402


@pytest.fixture
def empty_map():
    """5 m x 5 m free map, 0.1 m cells, origin (0, 0)."""
    return GridMap.empty(50, 50, 0.1)


@pytest.fixture
def wall_map():
    """Free 5x5 m map with a vertical wall at x = 2.5 m, gap at the top."""
    data = np.full((50, 50), FREE, dtype=np.int16)
    data[0:40, 25] = OCCUPIED
    return GridMap(data, 0.1, 0.0, 0.0)
