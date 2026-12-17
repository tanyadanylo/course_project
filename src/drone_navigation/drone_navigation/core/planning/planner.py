"""Planner interface shared by all grid search algorithms."""

from __future__ import annotations

from abc import ABC
from abc import abstractmethod
from dataclasses import dataclass
from dataclasses import field
from typing import Optional

from .planning_grid import PlanningGrid
from ..grid_map import Cell


@dataclass
class PlanResult:
    """Result of one planning request."""

    success: bool
    cells: list[Cell] = field(default_factory=list)
    expanded: int = 0
    cost: float = 0.0
    planning_time_ms: float = 0.0
    reason: str = ''

    @property
    def axial_moves(self) -> int:
        """Number of horizontal/vertical transitions."""
        return sum(
            1 for a, b in zip(self.cells, self.cells[1:])
            if (a[0] == b[0]) != (a[1] == b[1])
        )

    @property
    def diagonal_moves(self) -> int:
        """Number of diagonal transitions."""
        return sum(
            1 for a, b in zip(self.cells, self.cells[1:])
            if a[0] != b[0] and a[1] != b[1]
        )


class PathPlanner(ABC):
    """Abstract grid planner. New algorithms implement plan()."""

    name = 'abstract'

    @abstractmethod
    def plan(
        self, grid: PlanningGrid, start: Cell, goal: Cell
    ) -> PlanResult:
        """Find a path of cells from start to goal."""

    def describe(self) -> str:
        """Short human-readable description for logs."""
        return self.name


def validate_endpoints(
    grid: PlanningGrid, start: Cell, goal: Cell
) -> Optional[str]:
    """Return an error message if start/goal cannot be used."""
    if not grid.contains(start):
        return 'start outside map'
    if not grid.contains(goal):
        return 'goal outside map'
    if not grid.is_free(goal):
        return 'goal blocked'
    if not grid.is_free(start):
        return 'start blocked'
    return None
