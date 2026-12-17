"""Tests of the path follower: speed limit, slowdown, segment switching."""

import math

import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.path_follower import FollowerSettings
from drone_navigation.core.path_follower import PathFollower
from drone_navigation.core.path_follower import speed_limit
from drone_navigation.core.path_follower import turn_angle


@pytest.fixture
def follower():
    f = PathFollower(FollowerSettings(max_speed=0.7))
    f.set_path([Point2D(0, 0), Point2D(10, 0)])
    return f


def test_speed_never_exceeds_limit(follower):
    command = follower.compute(Point2D(0, 0))
    assert command.speed == pytest.approx(0.7)
    assert command.vx > 0 and abs(command.vy) < 1e-9


def test_slows_down_near_goal(follower):
    far = follower.compute(Point2D(5, 0)).speed
    near = follower.compute(Point2D(9.8, 0)).speed
    assert near < far
    assert near == pytest.approx(0.8 * 0.2, abs=1e-6)


def test_cross_track_correction(follower):
    command = follower.compute(Point2D(2, 0.5))
    assert command.vy < 0


def test_corner_slowdown_and_segments():
    f = PathFollower(FollowerSettings(max_speed=0.7, corner_speed=0.3))
    f.set_path([Point2D(0, 0), Point2D(5, 0), Point2D(5, 5)])
    straight = f.compute(Point2D(1, 0)).speed
    at_corner = f.compute(Point2D(4.7, 0)).speed
    assert at_corner < straight
    command = f.compute(Point2D(5.0, 1.0))
    assert f.next_index == 2 and command.vy > 0
    assert f.progress_length(Point2D(5.0, 1.0)) == pytest.approx(6.0)


def test_speed_limit_function():
    settings = FollowerSettings(max_speed=0.7)
    assert speed_limit(100, settings) == 0.7
    assert speed_limit(0.1, settings) == pytest.approx(0.08)
    assert speed_limit(100, settings, corner_distance=0.0) == pytest.approx(0.3)


def test_turn_angle():
    assert turn_angle(Point2D(0, 0), Point2D(1, 0), Point2D(1, 1)) == pytest.approx(90)
    assert turn_angle(Point2D(0, 0), Point2D(1, 0), Point2D(2, 0)) == pytest.approx(0)


def test_no_path_returns_stop():
    f = PathFollower(FollowerSettings())
    assert f.compute(Point2D(0, 0)).speed == 0
    assert f.remaining_length(Point2D(0, 0)) == 0
    assert f.progress_length(Point2D(0, 0)) == 0
    with pytest.raises(ValueError):
        f.set_path([Point2D(0, 0)])


def test_invalid_settings():
    with pytest.raises(ValueError):
        FollowerSettings(max_speed=0)
    with pytest.raises(ValueError):
        FollowerSettings(max_speed=0.5, min_speed=0.6)
    with pytest.raises(ValueError):
        FollowerSettings(lookahead=0)


def test_at_goal_zero_command(follower):
    command = follower.compute(Point2D(10, 0))
    assert command.speed == pytest.approx(0.0, abs=1e-9)
    assert math.isclose(command.remaining, 0.0, abs_tol=1e-9)
