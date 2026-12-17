"""Path post-processing: cells to metres, simplification and smoothing.

Smoothing modes (studied parameter of variant 6):
  off           - only collinear points are dropped (geometry unchanged);
  one_iteration - one pass of line-of-sight vertex removal;
  until_stable  - passes repeated until the path stops changing.
"""

from __future__ import annotations

from enum import Enum
import math
from typing import Sequence

from .planning_grid import PlanningGrid
from ..geometry import Point2D
from ..grid_map import Cell


class SmoothingMode(str, Enum):
    """Supported smoothing modes."""

    OFF = 'off'
    ONE_ITERATION = 'one_iteration'
    UNTIL_STABLE = 'until_stable'

    @classmethod
    def parse(cls, value: str) -> 'SmoothingMode':
        """Parse a configuration string."""
        try:
            return cls(value)
        except ValueError as error:
            allowed = ', '.join(mode.value for mode in cls)
            raise ValueError(
                f"Unknown smoothing mode '{value}', expected: {allowed}"
            ) from error


MAX_SMOOTHING_PASSES = 100


def cells_to_points(grid: PlanningGrid, cells: Sequence[Cell]) -> list[Point2D]:
    """Convert grid cells to metric cell centres."""
    return [Point2D(*grid.grid.cell_to_world(row, col)) for row, col in cells]


def remove_collinear(points: Sequence[Point2D]) -> list[Point2D]:
    """Drop interior points lying on a straight line with neighbours."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    for current, nxt in zip(points[1:-1], points[2:]):
        previous = result[-1]
        cross = ((current.x - previous.x) * (nxt.y - current.y)
                 - (current.y - previous.y) * (nxt.x - current.x))
        if abs(cross) > 1e-9:
            result.append(current)
    result.append(points[-1])
    return result


def line_of_sight(grid: PlanningGrid, a: Point2D, b: Point2D) -> bool:
    """Check that segment a-b crosses no blocked (inflated) cell."""
    length = math.hypot(b.x - a.x, b.y - a.y)
    step = grid.grid.resolution / 4.0
    samples = max(1, int(math.ceil(length / step)))
    for i in range(samples + 1):
        t = i / samples
        x = a.x + (b.x - a.x) * t
        y = a.y + (b.y - a.y) * t
        cell = grid.grid.world_to_cell(x, y)
        if not grid.contains(cell) or grid.blocked[cell]:
            return False
    return True


def smoothing_pass(grid: PlanningGrid, points: Sequence[Point2D]) -> list[Point2D]:
    """One iteration: remove each vertex whose neighbours see each other."""
    if len(points) <= 2:
        return list(points)
    result = [points[0]]
    index = 1
    while index < len(points) - 1:
        if line_of_sight(grid, result[-1], points[index + 1]):
            index += 1
            result.append(points[index])
            index += 1
        else:
            result.append(points[index])
            index += 1
    if result[-1] != points[-1]:
        result.append(points[-1])
    return result


def smooth_path(
    grid: PlanningGrid,
    points: Sequence[Point2D],
    mode: SmoothingMode,
) -> tuple[list[Point2D], int]:
    """Apply the smoothing mode; return the path and passes performed."""
    current = remove_collinear(points)
    if mode is SmoothingMode.OFF:
        return current, 0
    passes = 0
    limit = 1 if mode is SmoothingMode.ONE_ITERATION else MAX_SMOOTHING_PASSES
    while passes < limit:
        smoothed = remove_collinear(smoothing_pass(grid, current))
        passes += 1
        if smoothed == current:
            break
        current = smoothed
    return current, passes


def count_turns(points: Sequence[Point2D], min_angle_deg: float = 1.0) -> int:
    """Count direction changes between consecutive segments."""
    turns = 0
    threshold = math.radians(min_angle_deg)
    for a, b, c in zip(points, points[1:], points[2:]):
        heading_1 = math.atan2(b.y - a.y, b.x - a.x)
        heading_2 = math.atan2(c.y - b.y, c.x - b.x)
        delta = abs((heading_2 - heading_1 + math.pi) % (2 * math.pi) - math.pi)
        if delta > threshold:
            turns += 1
    return turns


def path_is_clear(
    grid: PlanningGrid, points: Sequence[Point2D], start_index: int = 0
) -> bool:
    """Check that the remaining part of a path is collision-free."""
    for a, b in zip(points[start_index:], points[start_index + 1:]):
        if not line_of_sight(grid, a, b):
            return False
    return True
