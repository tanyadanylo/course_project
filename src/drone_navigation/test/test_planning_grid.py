"""Tests of obstacle inflation by the safety margin."""

import numpy as np
import pytest

from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.grid_map import UNKNOWN
from drone_navigation.core.planning.planning_grid import disk_offsets
from drone_navigation.core.planning.planning_grid import inflate
from drone_navigation.core.planning.planning_grid import PlanningGrid


def test_disk_offsets_radius():
    offsets = disk_offsets(2)
    assert (2, 0) in offsets and (0, -2) in offsets
    assert (2, 2) not in offsets
    assert disk_offsets(0) == [(0, 0)]


def test_inflate_circle():
    mask = np.zeros((11, 11), dtype=bool)
    mask[5, 5] = True
    result = inflate(mask, 3)
    assert result[5, 8] and result[8, 5]
    assert not result[8, 8]
    assert inflate(mask, 0).sum() == 1


def test_margin_blocks_cells_near_wall(wall_map):
    grid = PlanningGrid.build(wall_map, safety_margin=0.5)
    assert grid.blocked[10, 25]
    assert grid.blocked[10, 20]      # 0.5 m from the wall
    assert not grid.blocked[10, 19]  # 0.6 m from the wall
    assert not grid.blocked[45, 25]  # gap above the wall


def test_unknown_cells_cost_or_block():
    grid_map = GridMap.empty(10, 10, 0.1, value=UNKNOWN)
    free_through = PlanningGrid.build(grid_map, 0.3, unknown_cost=3.0)
    assert not free_through.blocked.any()
    assert free_through.cost.max() == pytest.approx(3.0)
    blocked = PlanningGrid.build(grid_map, 0.3, allow_unknown=False)
    assert blocked.blocked.all()


def test_invalid_parameters(wall_map):
    with pytest.raises(ValueError):
        PlanningGrid.build(wall_map, -0.1)
    with pytest.raises(ValueError):
        PlanningGrid.build(wall_map, 0.3, unknown_cost=0.5)


def test_nearest_free_and_clearance(wall_map):
    grid = PlanningGrid.build(wall_map, safety_margin=0.3)
    assert grid.nearest_free((10, 10), 5) == (10, 10)
    free = grid.nearest_free((10, 24), 10)
    assert free is not None and not grid.blocked[free]
    assert grid.nearest_free((10, 25), 1) is None
    assert grid.nearest_free((-5, -5), 3) is None
    assert grid.clearance(2.05, 1.0, 3.0) == pytest.approx(0.4, abs=0.06)
    assert grid.clearance(0.5, 4.8, 0.3) == pytest.approx(0.3)


def test_is_free_and_occupied(wall_map):
    wall_map.data[0, 0] = OCCUPIED
    grid = PlanningGrid.build(wall_map, 0.0)
    assert grid.is_occupied((0, 0))
    assert not grid.is_free((0, 0))
    assert grid.is_free((0, 1))
    assert not grid.is_free((100, 100))
