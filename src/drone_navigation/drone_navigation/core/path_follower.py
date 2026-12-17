"""Path following: horizontal velocity command from position and path.

The follower steers to a look-ahead point (carrot) on the path. Speed is a
function of the remaining distance to the waypoint and of the distance to
the next sharp turn, and never exceeds the configured route speed limit.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

from .geometry import distance
from .geometry import Point2D


@dataclass
class FollowerSettings:
    """Path follower tuning."""

    max_speed: float = 0.7
    min_speed: float = 0.08
    approach_gain: float = 0.8
    lookahead: float = 0.35
    corner_speed: float = 0.3
    corner_gain: float = 0.8
    corner_angle_deg: float = 35.0

    def __post_init__(self) -> None:
        """Validate the settings."""
        if not 0.0 < self.max_speed <= 5.0:
            raise ValueError('max_speed must be in (0, 5] m/s')
        if self.min_speed < 0.0 or self.min_speed > self.max_speed:
            raise ValueError('min_speed must be in [0, max_speed]')
        if self.lookahead <= 0.0:
            raise ValueError('lookahead must be positive')


@dataclass
class VelocityCommand:
    """Horizontal velocity in the map frame and follower diagnostics."""

    vx: float
    vy: float
    remaining: float
    segment_index: int

    @property
    def speed(self) -> float:
        """Commanded horizontal speed."""
        return math.hypot(self.vx, self.vy)


STOP = VelocityCommand(0.0, 0.0, 0.0, 0)


def speed_limit(
    remaining: float, settings: FollowerSettings,
    corner_distance: Optional[float] = None,
) -> float:
    """Speed as a function of the distance to the goal and to the corner."""
    speed = min(settings.max_speed, settings.approach_gain * remaining)
    if corner_distance is not None:
        speed = min(
            speed,
            max(settings.corner_speed,
                settings.corner_gain * corner_distance + settings.corner_speed),
        )
    return max(min(speed, settings.max_speed), 0.0)


def turn_angle(a: Point2D, b: Point2D, c: Point2D) -> float:
    """Absolute heading change at vertex b, degrees."""
    h1 = math.atan2(b.y - a.y, b.x - a.x)
    h2 = math.atan2(c.y - b.y, c.x - b.x)
    return math.degrees(abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi))


class PathFollower:
    """Stateful follower of one planned path."""

    def __init__(self, settings: FollowerSettings) -> None:
        """Create a follower without a path."""
        self.settings = settings
        self.points: list[Point2D] = []
        self.segment = 1

    def set_path(self, points: Sequence[Point2D]) -> None:
        """Start following a new path (old one is discarded)."""
        if len(points) < 2:
            raise ValueError('A path needs at least two points')
        self.points = list(points)
        self.segment = 1

    def clear(self) -> None:
        """Forget the current path."""
        self.points = []
        self.segment = 1

    @property
    def has_path(self) -> bool:
        """True while a path is loaded."""
        return len(self.points) >= 2

    @property
    def next_index(self) -> int:
        """Index of the next path vertex."""
        return self.segment

    def remaining_length(self, position: Point2D) -> float:
        """Distance along the path from the position to the goal."""
        if not self.has_path:
            return 0.0
        total = distance(position, self.points[self.segment])
        for a, b in zip(self.points[self.segment:], self.points[self.segment + 1:]):
            total += distance(a, b)
        return total

    def progress_length(self, position: Point2D) -> float:
        """Arc length from the path start to the projection of position."""
        if not self.has_path:
            return 0.0
        travelled = 0.0
        for a, b in zip(self.points[:self.segment - 1], self.points[1:self.segment]):
            travelled += distance(a, b)
        a = self.points[self.segment - 1]
        b = self.points[self.segment]
        t = max(0.0, min(1.0, _projection_ratio(a, b, position)))
        return travelled + distance(a, b) * t

    def compute(self, position: Point2D) -> VelocityCommand:
        """Return the velocity command for the current position."""
        if not self.has_path:
            return STOP
        self._advance_segment(position)
        remaining = self.remaining_length(position)
        carrot = self._carrot(position)
        dx, dy = carrot.x - position.x, carrot.y - position.y
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return VelocityCommand(0.0, 0.0, remaining, self.segment)
        speed = speed_limit(remaining, self.settings, self._corner_distance(position))
        speed = max(speed, min(self.settings.min_speed, remaining))
        return VelocityCommand(dx / norm * speed, dy / norm * speed,
                               remaining, self.segment)

    def _advance_segment(self, position: Point2D) -> None:
        last = len(self.points) - 1
        while self.segment < last:
            a = self.points[self.segment - 1]
            b = self.points[self.segment]
            if _projection_ratio(a, b, position) >= 1.0 or distance(
                    position, b) < self.settings.lookahead * 0.5:
                self.segment += 1
            else:
                break

    def _carrot(self, position: Point2D) -> Point2D:
        a = self.points[self.segment - 1]
        b = self.points[self.segment]
        t = max(0.0, min(1.0, _projection_ratio(a, b, position)))
        projection = Point2D(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
        budget = self.settings.lookahead
        current = projection
        index = self.segment
        while index < len(self.points):
            target = self.points[index]
            step = distance(current, target)
            if step >= budget:
                ratio = budget / step if step > 0 else 0.0
                return Point2D(current.x + (target.x - current.x) * ratio,
                               current.y + (target.y - current.y) * ratio)
            budget -= step
            current = target
            index += 1
        return self.points[-1]

    def _corner_distance(self, position: Point2D) -> Optional[float]:
        if self.segment >= len(self.points) - 1:
            return None
        a = self.points[self.segment - 1]
        b = self.points[self.segment]
        c = self.points[self.segment + 1]
        if turn_angle(a, b, c) < self.settings.corner_angle_deg:
            return None
        return distance(position, b)


def _projection_ratio(a: Point2D, b: Point2D, p: Point2D) -> float:
    length_sq = (b.x - a.x) ** 2 + (b.y - a.y) ** 2
    if length_sq < 1e-12:
        return 1.0
    return ((p.x - a.x) * (b.x - a.x) + (p.y - a.y) * (b.y - a.y)) / length_sq
