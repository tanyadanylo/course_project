"""High-level planning: map + start + goal -> smoothed metric path."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import math
import time
from typing import Iterable, Optional, Sequence

from .path_processing import cells_to_points
from .path_processing import count_turns
from .path_processing import path_is_clear
from .path_processing import smooth_path
from .path_processing import SmoothingMode
from .planner import PathPlanner
from .planner import PlanResult
from .planning_grid import PlanningGrid
from ..geometry import path_length
from ..geometry import Point2D
from ..grid_map import GridMap


@dataclass
class PlanningSettings:
    """Parameters of map processing and path post-processing."""

    safety_margin: float = 0.5
    check_margin: float = 0.3
    allow_unknown: bool = True
    unknown_cost: float = 2.0
    smoothing: SmoothingMode = SmoothingMode.UNTIL_STABLE
    map_padding: float = 2.0
    endpoint_search_radius: float = 0.6
    goal_search_radius: float = 0.4


@dataclass
class PlannedPath:
    """A planned path and the metrics required by Table 7."""

    points: list[Point2D]
    raw: PlanResult
    smoothing_passes: int = 0
    planning_time_ms: float = 0.0
    turns: int = 0
    notes: list[str] = field(default_factory=list)

    @property
    def length(self) -> float:
        """Length of the published path, m."""
        return path_length(self.points)

    def as_dict(self) -> dict:
        """Metrics for logging."""
        return {
            'length_m': round(self.length, 3),
            'planning_ms': round(self.planning_time_ms, 2),
            'expanded': self.raw.expanded,
            'axial': self.raw.axial_moves,
            'diagonal': self.raw.diagonal_moves,
            'turns': self.turns,
            'vertices': len(self.points),
            'passes': self.smoothing_passes,
        }


class PathService:
    """Builds planning grids and runs the configured planner."""

    def __init__(self, planner: PathPlanner, settings: PlanningSettings):
        """Store the planner strategy and settings."""
        self.planner = planner
        self.settings = settings

    def build_grid(
        self,
        grid_map: GridMap,
        extra_obstacles: Iterable[Sequence[float]] = (),
        include_points: Iterable[Sequence[float]] = (),
        margin: Optional[float] = None,
    ) -> PlanningGrid:
        """Pad the map, add LiDAR obstacles and inflate by the margin."""
        padded = grid_map.padded_to_include(
            include_points, self.settings.map_padding
        )
        padded.mark_points(extra_obstacles)
        return PlanningGrid.build(
            padded,
            self.settings.safety_margin if margin is None else margin,
            allow_unknown=self.settings.allow_unknown,
            unknown_cost=self.settings.unknown_cost,
        )

    def plan(
        self, grid: PlanningGrid, start: Point2D, goal: Point2D
    ) -> PlannedPath:
        """Plan from a metric start to a metric goal.

        If the drone stands inside the safety margin (after braking near a
        new obstacle) the search starts from the nearest free cell and the
        real position is prepended to the path.
        """
        started = time.perf_counter()
        notes = []
        res = grid.grid.resolution
        start_cell = grid.grid.world_to_cell(*start)
        goal_cell = grid.grid.world_to_cell(*goal)
        free_start = grid.nearest_free(
            start_cell, int(math.ceil(self.settings.endpoint_search_radius / res))
        )
        free_goal = grid.nearest_free(
            goal_cell, int(math.ceil(self.settings.goal_search_radius / res))
        )
        if free_start is None or free_goal is None:
            reason = 'start blocked' if free_start is None else 'goal blocked'
            result = PlanResult(False, reason=reason)
            return PlannedPath([], result,
                               planning_time_ms=_elapsed_ms(started))
        if free_start != start_cell:
            notes.append('start moved out of safety margin')
        if free_goal != goal_cell:
            notes.append('goal moved out of safety margin')

        result = self.planner.plan(grid, free_start, free_goal)
        if not result.success:
            return PlannedPath([], result, notes=notes,
                               planning_time_ms=_elapsed_ms(started))

        points = cells_to_points(grid, result.cells)
        points[-1] = Point2D(goal.x, goal.y)
        if free_start == start_cell:
            points[0] = Point2D(start.x, start.y)
        else:
            points.insert(0, Point2D(start.x, start.y))
        smoothed, passes = smooth_path(grid, points, self.settings.smoothing)
        return PlannedPath(
            smoothed,
            result,
            smoothing_passes=passes,
            planning_time_ms=_elapsed_ms(started),
            turns=count_turns(smoothed),
            notes=notes,
        )

    def is_still_valid(
        self,
        grid: PlanningGrid,
        position: Point2D,
        points: Sequence[Point2D],
        next_index: int,
    ) -> bool:
        """Check the remaining path on a grid built with check_margin.

        The last goal_search_radius metres are not checked: a control point
        may stand closer to a wall than the margin, and the planner already
        accepted that final approach.
        """
        if next_index >= len(points):
            return True
        remaining = [position] + list(points[next_index:])
        remaining = truncate_end(remaining, self.settings.goal_search_radius)
        if len(remaining) < 2:
            return True
        return path_is_clear(grid, remaining)


def truncate_end(points: Sequence[Point2D], length: float) -> list[Point2D]:
    """Polyline without its last `length` metres."""
    points = list(points)
    while len(points) >= 2 and length > 0.0:
        a, b = points[-2], points[-1]
        segment = math.hypot(b.x - a.x, b.y - a.y)
        if segment > length:
            ratio = (segment - length) / segment
            points[-1] = Point2D(a.x + (b.x - a.x) * ratio, a.y + (b.y - a.y) * ratio)
            return points
        length -= segment
        points.pop()
    return points


def _elapsed_ms(started: float) -> float:
    return (time.perf_counter() - started) * 1000.0
