"""Tests of the mission route and waypoint confirmation (FR-4, FR-8)."""

import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.mission_route import MissionRoute


def make_route():
    return MissionRoute.from_lists([5.2, 7.8, 8.2, 5.8, 4.7],
                                   [0.2, -0.1, 0.8, 1.4, 0.5], 0.2)


def test_anchor_computes_targets():
    route = make_route()
    assert route.current_target is None
    route.anchor(Point2D(0.1, -0.1))
    assert route.targets[0] == pytest.approx((0.1 - 5.2, -0.1 - 0.2))
    assert route.current_target == route.targets[0]


def test_reach_and_confirm_sequence():
    route = make_route()
    route.anchor(Point2D(0, 0))
    assert not route.is_reached(Point2D(0, 0))
    assert route.is_reached(Point2D(-5.2, -0.05))
    result = route.confirm(Point2D(-5.1, -0.2), 12.0)
    assert result.error == pytest.approx(0.1)
    assert route.current_index == 1
    for target in list(route.targets[1:]):
        assert not route.is_complete
        route.confirm(target, 0.0)
    assert route.is_complete and route.current_target is None
    with pytest.raises(RuntimeError):
        route.confirm(Point2D(0, 0), 0.0)


def test_is_last():
    route = make_route()
    route.anchor(Point2D(0, 0))
    for _ in range(4):
        route.confirm(route.current_target, 0)
    assert route.is_last


def test_invalid_routes():
    with pytest.raises(ValueError):
        MissionRoute.from_lists([1, 2, 3], [0, 0, 0], 0.2)
    with pytest.raises(ValueError):
        MissionRoute.from_lists([1, 2, 3, 4], [0, 0, 0], 0.2)
    with pytest.raises(ValueError):
        MissionRoute.from_lists([1, 2, 3, 4], [0, 0, 0, 0], 0.0)
