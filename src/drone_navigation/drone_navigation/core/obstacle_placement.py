"""Choosing positions of test obstacles.

Requirements (section 9 and the lecturer's notes): the obstacle must lie on
the planned path of the drone, must not intersect walls, must not appear on
the drone or at a control point, and must leave a passage around it.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Optional, Sequence

from .geometry import distance
from .geometry import distance_to_polyline
from .geometry import Point2D
from .grid_map import GridMap
from .planning.path_service import PathService
from .planning.planning_grid import PlanningGrid
from .world_walls import Rect


@dataclass
class PlacementRules:
    """Constraints for a test obstacle (box of size x size metres)."""

    size: float = 0.6
    min_ahead: float = 2.0
    max_ahead: float = 6.0
    min_drone_distance: float = 1.8
    min_waypoint_distance: float = 1.2
    min_wall_gap: float = 0.15
    sample_step: float = 0.1


def box_points(center: Point2D, size: float, step: float) -> list[Point2D]:
    """Grid of points covering the box footprint."""
    count = max(1, int(math.ceil(size / step)))
    half = size / 2.0
    return [
        Point2D(center.x - half + size * i / count,
                center.y - half + size * j / count)
        for i in range(count + 1) for j in range(count + 1)
    ]


def sample_path(points: Sequence[Point2D], step: float) -> list[tuple[float, Point2D]]:
    """Return (arc_length, point) samples along a polyline."""
    samples = []
    travelled = 0.0
    for a, b in zip(points, points[1:]):
        length = distance(a, b)
        count = max(1, int(length / step))
        for i in range(count):
            t = i / count
            samples.append((travelled + length * t,
                            Point2D(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)))
        travelled += length
    if points:
        samples.append((travelled, points[-1]))
    return samples


class ObstaclePlacer:
    """Validates and randomly selects obstacle positions."""

    def __init__(
        self,
        service: PathService,
        rules: PlacementRules,
        walls: Sequence[Rect] = (),
    ) -> None:
        """Use the mission path service for the passage check.

        walls - exact wall rectangles of the world (if known); otherwise
        the clearance is measured on the map.
        """
        self.service = service
        self.rules = rules
        self.walls = list(walls)

    def wall_clearance(self, center: Point2D, grid: PlanningGrid) -> float:
        """Distance from the obstacle centre to the closest wall."""
        map_clearance = grid.clearance(center.x, center.y, 3.0)
        if not self.walls:
            return map_clearance
        exact = min(wall.distance(center.x, center.y) for wall in self.walls)
        return min(exact, map_clearance)

    def violations(
        self,
        center: Point2D,
        grid: PlanningGrid,
        drone: Point2D,
        waypoints: Sequence[Point2D],
        goal: Optional[Point2D] = None,
    ) -> list[str]:
        """List the rules violated by a candidate position."""
        rules = self.rules
        problems = []
        half_diag = rules.size / math.sqrt(2.0)
        if self.wall_clearance(center, grid) < half_diag + rules.min_wall_gap:
            problems.append('intersects or touches a wall')
        if distance(center, drone) < rules.min_drone_distance:
            problems.append('too close to the drone')
        if any(distance(center, w) < rules.min_waypoint_distance for w in waypoints):
            problems.append('too close to a control point')
        if goal is not None and not problems and not self.leaves_passage(
                center, grid, drone, goal):
            problems.append('blocks every passage')
        return problems

    def leaves_passage(
        self, center: Point2D, grid: PlanningGrid, drone: Point2D, goal: Point2D
    ) -> bool:
        """Check that a path to the goal exists with the obstacle added."""
        planning_grid = self.service.build_grid(
            grid.grid,
            box_points(center, self.rules.size, grid.grid.resolution / 2.0),
            include_points=[drone, goal],
        )
        return bool(self.service.plan(planning_grid, drone, goal).points)

    def choose_on_path(
        self,
        path: Sequence[Point2D],
        grid: PlanningGrid,
        drone: Point2D,
        waypoints: Sequence[Point2D],
        goal: Point2D,
        rng: random.Random,
    ) -> Optional[Point2D]:
        """Pick a random valid point on the remaining path ahead of the drone."""
        rules = self.rules
        candidates = [
            point for arc, point in sample_path(path, rules.sample_step)
            if rules.min_ahead <= arc <= rules.max_ahead
        ]
        rng.shuffle(candidates)
        for point in candidates[:40]:
            if not self.violations(point, grid, drone, waypoints, goal):
                return point
        return None

    def route_on_map(
        self, grid_map: GridMap, start: Point2D, targets: Sequence[Point2D],
        extra: Sequence[Point2D] = (),
    ) -> Optional[list[Point2D]]:
        """Full route start -> targets on a map; None if a leg fails."""
        grid = self.service.build_grid(grid_map, extra, [start, *targets])
        position = start
        route = [start]
        for target in targets:
            planned = self.service.plan(grid, position, target)
            if not planned.points:
                return None
            route.extend(planned.points[1:])
            position = target
        return route

    def validate_static(
        self, center: Point2D, truth: GridMap, start: Point2D,
        targets: Sequence[Point2D],
    ) -> list[str]:
        """Rules for an obstacle created before the flight (scenario T3)."""
        grid = self.service.build_grid(truth, (), [start, *targets])
        problems = self.violations(center, grid, start, targets)
        baseline = self.route_on_map(truth, start, targets)
        if baseline is None or distance_to_polyline(
                center, baseline) > self.rules.size / 2:
            problems.append('not on the planned route')
        footprint = box_points(center, self.rules.size, truth.resolution / 2)
        if self.route_on_map(truth, start, targets, footprint) is None:
            problems.append('blocks every passage')
        return problems
