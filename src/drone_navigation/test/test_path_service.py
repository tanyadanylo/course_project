"""Tests of the high-level planning service."""

import numpy as np
import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.planning.factory import create_planner
from drone_navigation.core.planning.path_processing import SmoothingMode
from drone_navigation.core.planning.path_service import PathService
from drone_navigation.core.planning.path_service import PlanningSettings


@pytest.fixture
def service():
    return PathService(create_planner('B'), PlanningSettings(safety_margin=0.3))


def wall_map():
    data = np.zeros((50, 50), dtype=np.int16)
    data[0:40, 25] = OCCUPIED
    return GridMap(data, 0.1, 0.0, 0.0)


def test_plan_around_wall(service):
    grid = service.build_grid(wall_map())
    planned = service.plan(grid, Point2D(1.0, 1.0), Point2D(4.0, 1.0))
    assert planned.points[0] == Point2D(1.0, 1.0)
    assert planned.points[-1] == Point2D(4.0, 1.0)
    assert planned.length > 6.0
    stats = planned.as_dict()
    assert stats['expanded'] > 0 and stats['vertices'] == len(planned.points)


def test_start_inside_margin_is_moved(service):
    grid = service.build_grid(wall_map())
    planned = service.plan(grid, Point2D(2.35, 1.0), Point2D(1.0, 1.0))
    assert planned.points
    assert planned.points[0] == Point2D(2.35, 1.0)
    assert 'start moved out of safety margin' in planned.notes


def test_goal_blocked_and_no_path(service):
    deep = PathService(create_planner('B'), PlanningSettings(safety_margin=0.5))
    grid = deep.build_grid(wall_map())
    assert not deep.plan(grid, Point2D(1, 1), Point2D(2.5, 1.0)).points
    grid = service.build_grid(wall_map())
    closed = wall_map()
    closed.data[:, 25] = OCCUPIED
    grid = service.build_grid(closed)
    planned = service.plan(grid, Point2D(1, 1), Point2D(4, 1))
    assert not planned.points and planned.raw.reason == 'no path'


def test_goal_outside_map_planned_through_unknown(service):
    grid = service.build_grid(GridMap.empty(20, 20, 0.1), include_points=[(4.0, 4.0)])
    planned = service.plan(grid, Point2D(0.5, 0.5), Point2D(4.0, 4.0))
    assert planned.points and planned.points[-1] == Point2D(4.0, 4.0)


def test_extra_obstacles_invalidate_path(service):
    grid = service.build_grid(GridMap.empty(50, 50, 0.1))
    path = [Point2D(0.5, 2.5), Point2D(4.5, 2.5)]
    assert service.is_still_valid(grid, Point2D(0.5, 2.5), path, 1)
    blocked = service.build_grid(GridMap.empty(50, 50, 0.1), [(2.5, 2.5)])
    assert not service.is_still_valid(blocked, Point2D(0.5, 2.5), path, 1)
    assert service.is_still_valid(blocked, Point2D(0.5, 2.5), path, 5)


def test_smoothing_setting_changes_vertices():
    grid_map = wall_map()
    results = {}
    for mode in SmoothingMode:
        svc = PathService(create_planner('B'), PlanningSettings(0.3, smoothing=mode))
        planned = svc.plan(svc.build_grid(grid_map), Point2D(1, 1), Point2D(4, 1))
        results[mode] = planned
    assert results[SmoothingMode.UNTIL_STABLE].turns <= results[SmoothingMode.OFF].turns
    assert results[SmoothingMode.UNTIL_STABLE].length <= \
        results[SmoothingMode.OFF].length + 1e-9


def test_goal_inside_margin_is_still_reached(service):
    """A control point close to a wall: search starts near it, path ends at it."""
    grid = service.build_grid(wall_map())
    goal = Point2D(2.2, 1.0)  # 0.25 m from the wall face, inside the margin
    planned = service.plan(grid, Point2D(1, 1), goal)
    assert planned.points[-1] == goal
    assert 'goal moved out of safety margin' in planned.notes


def test_truncate_end():
    from drone_navigation.core.planning.path_service import truncate_end
    points = [Point2D(0, 0), Point2D(1, 0), Point2D(1, 1)]
    assert truncate_end(points, 0.5) == [Point2D(0, 0), Point2D(1, 0), Point2D(1, 0.5)]
    assert truncate_end(points, 1.5) == [Point2D(0, 0), Point2D(0.5, 0)]
    assert truncate_end(points, 5.0) == [Point2D(0, 0)]


def test_final_approach_into_margin_is_not_blocked(service):
    grid = service.build_grid(wall_map())
    path = [Point2D(1.0, 1.0), Point2D(2.2, 1.0)]  # ends 0.25 m from the wall
    assert service.is_still_valid(grid, Point2D(1.0, 1.0), path, 1)
