"""Mission metrics of Table 7."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import math
from typing import Optional

from .geometry import distance
from .geometry import Point2D


@dataclass
class MissionMetrics:
    """Accumulates indicators during one mission."""

    planned_length: float = 0.0
    initial_planned_length: Optional[float] = None
    travelled: float = 0.0
    planning_time_ms: float = 0.0
    expanded: int = 0
    plans: int = 0
    replans: int = 0
    initial_axial: Optional[int] = None
    initial_diagonal: Optional[int] = None
    initial_turns: Optional[int] = None
    turns_total: int = 0
    min_clearance: Optional[float] = None
    takeoff_time: Optional[float] = None
    landed_time: Optional[float] = None
    waypoint_errors: list[float] = field(default_factory=list)
    success: bool = False
    result: str = 'not started'
    _last_position: Optional[Point2D] = None

    def add_plan(self, stats: dict, is_replan: bool) -> None:
        """Register one published path (stats from PlannedPath.as_dict)."""
        self.plans += 1
        if is_replan:
            self.replans += 1
        self.planning_time_ms += stats['planning_ms']
        self.expanded += stats['expanded']
        self.turns_total += stats['turns']
        if self.initial_axial is None:
            self.initial_axial = stats['axial']
            self.initial_diagonal = stats['diagonal']
            self.initial_turns = stats['turns']
            self.initial_planned_length = stats['length_m']

    def add_leg_length(self, length: float) -> None:
        """Planned length of the path that was actually used for a leg."""
        self.planned_length += length

    def update_position(self, position: Point2D, min_step: float = 0.02) -> None:
        """Integrate travelled distance from odometry."""
        if self._last_position is None:
            self._last_position = position
            return
        step = distance(self._last_position, position)
        if step >= min_step:
            self.travelled += step
            self._last_position = position

    def update_clearance(self, value: Optional[float]) -> None:
        """Track the minimal valid LiDAR distance in flight."""
        if value is None or not math.isfinite(value):
            return
        if self.min_clearance is None or value < self.min_clearance:
            self.min_clearance = value

    @property
    def duration(self) -> Optional[float]:
        """Mission time from takeoff to landing, s."""
        if self.takeoff_time is None or self.landed_time is None:
            return None
        return self.landed_time - self.takeoff_time

    def summary(self) -> dict:
        """Return a dictionary for the mission summary file."""
        def rounded(value, digits=3):
            return None if value is None else round(value, digits)

        return {
            'result': self.result,
            'success': self.success,
            'planned_length_m': rounded(self.planned_length),
            'initial_planned_length_m': rounded(self.initial_planned_length),
            'travelled_m': rounded(self.travelled),
            'planning_time_ms': rounded(self.planning_time_ms, 1),
            'expanded_cells': self.expanded,
            'plans': self.plans,
            'replans': self.replans,
            'initial_axial_moves': self.initial_axial,
            'initial_diagonal_moves': self.initial_diagonal,
            'initial_turns': self.initial_turns,
            'turns_total': self.turns_total,
            'duration_s': rounded(self.duration, 2),
            'min_lidar_m': rounded(self.min_clearance),
            'waypoint_errors_m': [round(e, 3) for e in self.waypoint_errors],
            'mean_error_m': rounded(
                sum(self.waypoint_errors) / len(self.waypoint_errors)
                if self.waypoint_errors else None),
            'max_error_m': rounded(max(self.waypoint_errors)
                                   if self.waypoint_errors else None),
        }
