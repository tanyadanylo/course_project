"""Tests of path simplification, smoothing modes and path checks."""

import numpy as np
import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.planning.astar import AStarPlanner
from drone_navigation.core.planning.path_processing import cells_to_points
from drone_navigation.core.planning.path_processing import count_turns
from drone_navigation.core.planning.path_processing import line_of_sight
from drone_navigation.core.planning.path_processing import path_is_clear
from drone_navigation.core.planning.path_processing import remove_collinear
from drone_navigation.core.planning.path_processing import smooth_path
from drone_navigation.core.planning.path_processing import smoothing_pass
from drone_navigation.core.planning.path_processing import SmoothingMode
from drone_navigation.core.planning.planning_grid import PlanningGrid


@pytest.fixture
def corridor():
    data = np.zeros((40, 40), dtype=np.int16)
    data[0:30, 20] = OCCUPIED
    return PlanningGrid.build(GridMap(data, 0.1, 0.0, 0.0), 0.3)


def test_parse_modes():
    assert SmoothingMode.parse('off') is SmoothingMode.OFF
    with pytest.raises(ValueError):
        SmoothingMode.parse('twice')


def test_remove_collinear():
    points = [Point2D(0, 0), Point2D(1, 0), Point2D(2, 0), Point2D(2, 1)]
    assert remove_collinear(points) == [Point2D(0, 0), Point2D(2, 0), Point2D(2, 1)]
    assert remove_collinear(points[:2]) == points[:2]


def test_line_of_sight(corridor):
    assert line_of_sight(corridor, Point2D(0.5, 0.5), Point2D(0.5, 3.5))
    assert not line_of_sight(corridor, Point2D(0.5, 0.5), Point2D(3.5, 0.5))
    assert not line_of_sight(corridor, Point2D(0.5, 0.5), Point2D(9.0, 0.5))


def test_turn_counting():
    square = [Point2D(0, 0), Point2D(1, 0), Point2D(1, 1), Point2D(0, 1)]
    assert count_turns(square) == 2
    assert count_turns([Point2D(0, 0), Point2D(1, 0), Point2D(2, 0)]) == 0


def test_smoothing_modes_reduce_turns(corridor):
    result = AStarPlanner(8).plan(corridor, (5, 5), (5, 35))
    points = cells_to_points(corridor, result.cells)
    off, passes_off = smooth_path(corridor, points, SmoothingMode.OFF)
    one, passes_one = smooth_path(corridor, points, SmoothingMode.ONE_ITERATION)
    stable, passes_stable = smooth_path(corridor, points, SmoothingMode.UNTIL_STABLE)
    assert passes_off == 0 and passes_one == 1 and passes_stable >= 1
    assert count_turns(stable) <= count_turns(one) <= count_turns(off)
    for path in (off, one, stable):
        assert path[0] == points[0] and path[-1] == points[-1]
        assert path_is_clear(corridor, path)
    assert smooth_path(corridor, stable, SmoothingMode.UNTIL_STABLE)[0] == stable


def test_smoothing_pass_short_paths(corridor):
    two = [Point2D(0.5, 0.5), Point2D(0.6, 0.6)]
    assert smoothing_pass(corridor, two) == two


def test_path_is_clear_detects_new_obstacle(corridor):
    path = [Point2D(0.5, 3.5), Point2D(3.5, 3.5)]
    assert path_is_clear(corridor, path)
    corridor.blocked[35, 30] = True
    assert not path_is_clear(corridor, path)
    assert path_is_clear(corridor, path, start_index=1)
