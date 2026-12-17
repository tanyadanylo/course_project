"""Tests of the occupancy grid and coordinate conversion, formulas (5)-(6)."""

import numpy as np
import pytest

from drone_navigation.core.grid_map import FREE
from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.grid_map import UNKNOWN


def test_world_to_cell_uses_floor():
    grid = GridMap.empty(10, 10, 0.5, origin_x=-1.0, origin_y=-2.0)
    assert grid.world_to_cell(-1.0, -2.0) == (0, 0)
    assert grid.world_to_cell(-0.51, -1.49) == (1, 0)
    assert grid.world_to_cell(-1.01, -2.0) == (0, -1)


def test_cell_to_world_returns_centre():
    grid = GridMap.empty(10, 10, 0.5, origin_x=-1.0, origin_y=-2.0)
    assert grid.cell_to_world(0, 0) == pytest.approx((-0.75, -1.75))
    row, col = grid.world_to_cell(*grid.cell_to_world(3, 7))
    assert (row, col) == (3, 7)


def test_value_outside_is_unknown(empty_map):
    assert empty_map.value(-1, 0) == UNKNOWN
    assert empty_map.value(0, 0) == FREE


def test_from_flat_row_major():
    grid = GridMap.from_flat([0, 100, -1, 0, 0, 0], 3, 2, 1.0, 0.0, 0.0)
    assert grid.value(0, 1) == OCCUPIED
    assert grid.value(0, 2) == UNKNOWN
    with pytest.raises(ValueError):
        GridMap.from_flat([0, 1], 3, 2, 1.0, 0.0, 0.0)


def test_invalid_grid_rejected():
    with pytest.raises(ValueError):
        GridMap(np.zeros((2, 2)), 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        GridMap(np.zeros(4), 0.1, 0.0, 0.0)


def test_padding_keeps_data_and_adds_unknown(empty_map):
    empty_map.data[10, 10] = OCCUPIED
    padded = empty_map.padded_to_include([(-1.0, 6.0)], margin=0.5)
    assert padded.origin_x <= -1.5 + 1e-9
    assert padded.origin_y == pytest.approx(0.0)
    x, y = empty_map.cell_to_world(10, 10)
    assert padded.value(*padded.world_to_cell(x, y)) == OCCUPIED
    assert padded.value(*padded.world_to_cell(-1.0, 6.0)) == UNKNOWN
    assert empty_map.padded_to_include([], 1.0).width == empty_map.width


def test_mark_points_counts_changes(empty_map):
    assert empty_map.mark_points([(0.05, 0.05), (0.06, 0.06), (9, 9)]) == 1
    assert empty_map.value(0, 0) == OCCUPIED
