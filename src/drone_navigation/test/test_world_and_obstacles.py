"""Tests of world wall parsing, obstacle placement rules and the spawner."""

import random

import pytest

from drone_navigation.core.gazebo_spawner import box_sdf
from drone_navigation.core.gazebo_spawner import GazeboSpawner
from drone_navigation.core.geometry import absolute_targets
from drone_navigation.core.geometry import Point2D
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.obstacle_placement import box_points
from drone_navigation.core.obstacle_placement import ObstaclePlacer
from drone_navigation.core.obstacle_placement import PlacementRules
from drone_navigation.core.obstacle_placement import sample_path
from drone_navigation.core.planning.factory import create_planner
from drone_navigation.core.planning.path_service import PathService
from drone_navigation.core.planning.path_service import PlanningSettings
from drone_navigation.core.world_walls import load_walls
from drone_navigation.core.world_walls import nearest_wall
from drone_navigation.core.world_walls import rasterize
from drone_navigation.core.world_walls import Rect
from offline_sim import WORLD

TARGETS = absolute_targets((0, 0), zip([5.2, 7.8, 8.2, 5.8, 4.7],
                                       [0.2, -0.1, 0.8, 1.4, 0.5]))


@pytest.fixture(scope='module')
def walls():
    return load_walls(str(WORLD))


@pytest.fixture(scope='module')
def placer(walls):
    service = PathService(create_planner('B'), PlanningSettings())
    return ObstaclePlacer(service, PlacementRules(), walls)


def test_lab_world_walls(walls):
    assert len(walls) == 14
    wall_7 = next(w for w in walls if w.name == 'Wall_7')
    assert (wall_7.x_min, wall_7.x_max) == pytest.approx((-4.1, -3.9))
    assert (wall_7.y_min, wall_7.y_max) == pytest.approx((-4.0, 4.0))


def test_original_p5_is_inside_wall_and_adjusted_is_free(walls):
    """R06 point (4.0; 0.5) lies in Wall_7; the adjusted (4.7; 0.5) does not."""
    name, dist = nearest_wall(walls, -4.0, -0.5)
    assert name == 'Wall_7' and dist == 0.0
    for target in TARGETS:
        assert nearest_wall(walls, *target)[1] >= 0.6


def test_rect_distance():
    rect = Rect('r', 0, 1, 0, 1)
    assert rect.distance(0.5, 0.5) == 0
    assert rect.distance(2, 1) == pytest.approx(1)


def test_rasterize_marks_walls(walls):
    grid = rasterize(walls)
    assert grid.value(*grid.world_to_cell(-4.0, 0.0)) == OCCUPIED
    assert grid.value(*grid.world_to_cell(-5.5, 0.0)) == 0


def test_static_obstacle_of_scenario_t3_is_valid(placer, walls):
    problems = placer.validate_static(Point2D(-2.6, 6.2), rasterize(walls),
                                      Point2D(0, 0), TARGETS)
    assert problems == []


def test_static_obstacle_rules_reject_bad_positions(placer, walls):
    truth = rasterize(walls)
    on_wall = placer.validate_static(Point2D(-4.0, 1.0), truth, Point2D(0, 0), TARGETS)
    assert 'intersects or touches a wall' in on_wall
    on_drone = placer.validate_static(Point2D(0.3, 0.0), truth, Point2D(0, 0), TARGETS)
    assert 'too close to the drone' in on_drone
    at_goal = placer.validate_static(TARGETS[0], truth, Point2D(0, 0), TARGETS)
    assert 'too close to a control point' in at_goal
    off_route = placer.validate_static(Point2D(5.0, -5.5), truth, Point2D(0, 0), TARGETS)
    assert 'not on the planned route' in off_route


def test_dynamic_choice_is_on_path_and_valid(placer, walls):
    service = placer.service
    grid = service.build_grid(rasterize(walls))
    path = service.plan(grid, Point2D(0, 0), TARGETS[0]).points
    center = placer.choose_on_path(path, grid, Point2D(0, 0), TARGETS, TARGETS[0],
                                   random.Random(3))
    assert center is not None
    assert placer.violations(center, grid, Point2D(0, 0), TARGETS, TARGETS[0]) == []


def test_dynamic_choice_none_when_path_too_short(placer, walls):
    grid = placer.service.build_grid(rasterize(walls))
    assert placer.choose_on_path([Point2D(0, 0), Point2D(0.5, 0)], grid,
                                 Point2D(0, 0), TARGETS, TARGETS[0],
                                 random.Random(1)) is None


def test_sample_path_and_box_points():
    samples = sample_path([Point2D(0, 0), Point2D(1, 0)], 0.25)
    assert samples[0][0] == 0 and samples[-1] == (1.0, Point2D(1, 0))
    assert len(box_points(Point2D(0, 0), 0.6, 0.3)) == 9


def test_spawner_builds_command_and_parses_reply():
    calls = []

    def runner(command, timeout):
        calls.append(command)
        return 'data: true\n'

    spawner = GazeboSpawner('maze', runner)
    assert spawner.spawn_box('box', 1.0, 2.0, 0.6, 3.0)
    assert calls[0][3] == '/world/maze/create'
    assert '1.000 2.000 1.500' in calls[0][-1]
    assert GazeboSpawner('maze', lambda c, t: 'data: false').spawn_box(
        'b', 0, 0, 1, 1) is False

    def failing(command, timeout):
        raise OSError('gz missing')

    assert GazeboSpawner('maze', failing).spawn_box('b', 0, 0, 1, 1) is False
    assert '<box><size>0.6 0.6 3.0</size></box>' in box_sdf('b', 0, 0, 0.6, 3.0)
