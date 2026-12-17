"""Tests of LiDAR processing, data watchdog and obstacle memory."""

import math

import pytest

from drone_navigation.core.safety import DataWatchdog
from drone_navigation.core.safety import min_range
from drone_navigation.core.safety import min_range_in_direction
from drone_navigation.core.safety import ObstacleMemory
from drone_navigation.core.safety import scan_to_points
from drone_navigation.core.safety import ScanData


def scan(values):
    return ScanData(values, -math.pi, 2 * math.pi / len(values), 0.15, 10.0)


def test_min_range_ignores_invalid():
    data = scan([float('inf'), 0.1, 2.0, float('nan'), 3.0, 20.0, 1.5, 4.0])
    assert min_range(data) == pytest.approx(1.5)
    assert min_range(scan([float('inf')] * 4)) is None


def test_min_range_in_direction():
    values = [5.0] * 8
    values[4] = 0.4   # angle 0 (forward)
    values[0] = 0.3   # angle -pi (backward)
    data = scan(values)
    assert min_range_in_direction(data, 0.0, math.radians(30)) == pytest.approx(0.4)
    assert min_range_in_direction(data, math.pi, math.radians(30)) == pytest.approx(0.3)
    assert min_range_in_direction(data, math.pi / 2, math.radians(10)) == 5.0


def test_scan_projection_with_yaw():
    values = [float('inf')] * 4
    values[2] = 2.0  # angle 0
    points = scan_to_points(scan(values), 1.0, 1.0, math.pi / 2, 5.0)
    assert len(points) == 1
    assert points[0].x == pytest.approx(1.0) and points[0].y == pytest.approx(3.0)
    assert scan_to_points(scan(values), 0, 0, 0, 1.0) == []


def test_watchdog():
    dog = DataWatchdog({'pose': 1.0, 'scan': 2.0})
    assert set(dog.missing(0.0)) == {'pose', 'scan'}
    dog.update('pose', 10.0)
    dog.update('scan', 10.0)
    assert dog.all_fresh(10.5)
    assert dog.missing(11.5) == ['pose']
    assert dog.missing(11.5, names=('scan',)) == []


def test_obstacle_memory_confirmation():
    memory = ObstacleMemory(0.1, confirmations=2)
    memory.add([(1.01, 1.01), (1.02, 1.02)])
    assert memory.confirmed_points() == []
    memory.add([(1.03, 1.04)])
    points = memory.confirmed_points()
    assert len(points) == 1
    assert points[0].x == pytest.approx(1.05)
