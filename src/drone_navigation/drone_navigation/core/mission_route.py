"""Mission route: ordered control points and waypoint reach checking."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from typing import Optional, Sequence

from .geometry import absolute_targets
from .geometry import Point2D
from .geometry import waypoint_error

MIN_WAYPOINTS = 4


@dataclass
class WaypointResult:
    """Outcome of one waypoint (Table 7: waypoint error)."""

    index: int
    target: Point2D
    actual: Point2D
    error: float
    reached_at: float


@dataclass
class MissionRoute:
    """Absolute route built from offsets relative to the start position."""

    offsets: list[tuple[float, float]]
    tolerance: float = 0.20
    targets: list[Point2D] = field(default_factory=list)
    current_index: int = 0
    results: list[WaypointResult] = field(default_factory=list)

    def __post_init__(self) -> None:
        """Validate route offsets and tolerance."""
        if len(self.offsets) < MIN_WAYPOINTS:
            raise ValueError(
                f'Route needs at least {MIN_WAYPOINTS} waypoints (FR-4)'
            )
        if not self.tolerance > 0.0:
            raise ValueError('Waypoint tolerance must be positive')

    @classmethod
    def from_lists(
        cls, dx: Sequence[float], dy: Sequence[float], tolerance: float
    ) -> 'MissionRoute':
        """Build a route from parallel dx/dy lists (ROS parameter format)."""
        if len(dx) != len(dy):
            raise ValueError('route_dx and route_dy differ in length')
        return cls(list(zip(map(float, dx), map(float, dy))), tolerance)

    def anchor(self, start: Point2D) -> None:
        """Fix the start position and compute absolute targets."""
        self.targets = absolute_targets(start, self.offsets)
        self.current_index = 0
        self.results = []

    @property
    def is_anchored(self) -> bool:
        """True after anchor() was called."""
        return bool(self.targets)

    @property
    def current_target(self) -> Optional[Point2D]:
        """Target that the drone flies to now."""
        if not self.is_anchored or self.is_complete:
            return None
        return self.targets[self.current_index]

    @property
    def is_complete(self) -> bool:
        """True after the last waypoint was confirmed."""
        return self.current_index >= len(self.offsets)

    @property
    def is_last(self) -> bool:
        """True while flying to the final waypoint."""
        return self.current_index == len(self.offsets) - 1

    def is_reached(self, position: Point2D) -> bool:
        """Check the current waypoint against the tolerance (FR-8)."""
        target = self.current_target
        return target is not None and waypoint_error(
            position, target) <= self.tolerance

    def confirm(self, position: Point2D, stamp: float) -> WaypointResult:
        """Record the waypoint result and switch to the next one."""
        target = self.current_target
        if target is None:
            raise RuntimeError('No active waypoint to confirm')
        result = WaypointResult(
            self.current_index, target, position,
            waypoint_error(position, target), stamp,
        )
        self.results.append(result)
        self.current_index += 1
        return result
