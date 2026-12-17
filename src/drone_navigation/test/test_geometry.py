"""Tests of geometry helpers and formulas (3), (4), (8)."""

import math

import pytest

from drone_navigation.core.geometry import absolute_targets
from drone_navigation.core.geometry import distance_to_polyline
from drone_navigation.core.geometry import distance_to_segment
from drone_navigation.core.geometry import normalize_angle
from drone_navigation.core.geometry import path_length
from drone_navigation.core.geometry import Point2D
from drone_navigation.core.geometry import waypoint_error
from drone_navigation.core.geometry import yaw_from_quaternion


def test_absolute_targets_subtract_offsets():
    targets = absolute_targets((1.0, -2.0), [(5.2, 0.2), (4.0, -0.5)])
    assert targets[0] == pytest.approx((1.0 - 5.2, -2.0 - 0.2))
    assert targets[1] == pytest.approx((-3.0, -1.5))


def test_waypoint_error_formula():
    assert waypoint_error((3.0, 4.0), (0.0, 0.0)) == pytest.approx(5.0)
    assert waypoint_error((1.0, 1.0), (1.0, 1.0)) == 0.0


def test_path_length_and_empty_path():
    assert path_length([(0, 0), (3, 4), (3, 0)]) == pytest.approx(9.0)
    assert path_length([]) == 0.0
    assert path_length([(1, 1)]) == 0.0


def test_yaw_from_quaternion():
    half = math.radians(90) / 2
    assert yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)) == \
        pytest.approx(math.pi / 2)


def test_normalize_angle_wraps():
    assert normalize_angle(3 * math.pi) == pytest.approx(-math.pi)
    assert normalize_angle(0.5) == pytest.approx(0.5)


def test_distance_to_segment_and_polyline():
    assert distance_to_segment((1, 1), (0, 0), (2, 0)) == pytest.approx(1.0)
    assert distance_to_segment((3, 0), (0, 0), (2, 0)) == pytest.approx(1.0)
    assert distance_to_segment((1, 1), (0, 0), (0, 0)) == pytest.approx(math.sqrt(2))
    assert distance_to_polyline(Point2D(1, 2), [(0, 0), (2, 0), (2, 2)]) == \
        pytest.approx(1.0)
    assert distance_to_polyline((5, 5), [(5, 6)]) == pytest.approx(1.0)
