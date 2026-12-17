"""Basic 2D geometry used by the mission, planner and metrics."""

from __future__ import annotations

import math
from typing import Iterable, NamedTuple, Sequence


class Point2D(NamedTuple):
    """Point in the horizontal plane, metres."""

    x: float
    y: float


def distance(a: Sequence[float], b: Sequence[float]) -> float:
    """Return the Euclidean distance between two points."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def waypoint_error(actual: Sequence[float], target: Sequence[float]) -> float:
    """Waypoint error e = sqrt((x_a - x_t)^2 + (y_a - y_t)^2), formula (8)."""
    return distance(actual, target)


def path_length(points: Iterable[Sequence[float]]) -> float:
    """Return the sum of segment lengths of a polyline."""
    total = 0.0
    previous = None
    for point in points:
        if previous is not None:
            total += distance(previous, point)
        previous = point
    return total


def absolute_targets(
    start: Sequence[float],
    offsets: Iterable[Sequence[float]],
) -> list[Point2D]:
    """Convert route offsets to absolute targets, formulas (3) and (4).

    x_target = x0 - dx, y_target = y0 - dy.
    """
    x0, y0 = start[0], start[1]
    return [Point2D(x0 - dx, y0 - dy) for dx, dy in offsets]


def distance_to_segment(
    p: Sequence[float], a: Sequence[float], b: Sequence[float]
) -> float:
    """Shortest distance from point p to segment a-b."""
    length_sq = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2
    if length_sq == 0.0:
        return distance(p, a)
    t = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(p[0] - (a[0] + t * (b[0] - a[0])),
                      p[1] - (a[1] + t * (b[1] - a[1])))


def distance_to_polyline(p: Sequence[float], points: Sequence[Sequence[float]]) -> float:
    """Shortest distance from point p to a polyline (inf if empty)."""
    if len(points) == 1:
        return distance(p, points[0])
    return min((distance_to_segment(p, a, b) for a, b in zip(points, points[1:])),
               default=math.inf)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw angle (rad) of a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Wrap an angle to the range [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
