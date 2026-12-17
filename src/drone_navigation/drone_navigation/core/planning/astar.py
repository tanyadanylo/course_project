"""A*, Weighted A* and Dijkstra on an occupancy planning grid."""

from __future__ import annotations

import heapq
import math
import time

from .heuristics import get_heuristic
from .heuristics import Heuristic
from .heuristics import zero
from .neighborhoods import get_moves
from .neighborhoods import Move
from .planner import PathPlanner
from .planner import PlanResult
from .planner import validate_endpoints
from .planning_grid import PlanningGrid
from ..grid_map import Cell


class AStarPlanner(PathPlanner):
    """Best-first search with f(n) = g(n) + w * h(n), formula (7).

    Diagonal moves through a corner of an obstacle (when one of the two
    adjacent axial cells is blocked) are forbidden.
    """

    name = 'astar'

    def __init__(
        self,
        connectivity: int = 8,
        heuristic: str = 'diagonal',
        weight: float = 1.0,
    ) -> None:
        """Configure neighbourhood, heuristic and weight."""
        if weight < 0.0:
            raise ValueError('Heuristic weight must not be negative')
        self.connectivity = connectivity
        self.moves: tuple[Move, ...] = get_moves(connectivity)
        self.heuristic_name = heuristic
        self.heuristic: Heuristic = get_heuristic(heuristic)
        self.weight = float(weight)

    def describe(self) -> str:
        """Return e.g. 'astar(8, diagonal, w=1.0)'."""
        return (
            f'{self.name}({self.connectivity}, {self.heuristic_name}, '
            f'w={self.weight:g})'
        )

    def plan(self, grid: PlanningGrid, start: Cell, goal: Cell) -> PlanResult:
        """Search a path; expanded counts cells taken from the open set."""
        started = time.perf_counter()
        error = validate_endpoints(grid, start, goal)
        if error is not None:
            return PlanResult(False, reason=error,
                              planning_time_ms=_elapsed_ms(started))

        rows, cols = grid.shape
        blocked = grid.blocked.ravel().tolist()
        cost = grid.cost.ravel().tolist()
        goal_row, goal_col = goal
        goal_index = goal_row * cols + goal_col
        start_index = start[0] * cols + start[1]
        heuristic = self.heuristic
        weight = self.weight

        g_score = {start_index: 0.0}
        parent = {start_index: -1}
        closed = set()
        counter = 0
        open_heap = [(weight * heuristic(start[0], start[1], goal_row,
                                         goal_col), counter, start_index)]
        expanded = 0

        while open_heap:
            _, _, index = heapq.heappop(open_heap)
            if index in closed:
                continue
            closed.add(index)
            expanded += 1
            if index == goal_index:
                cells = _reconstruct(parent, index, cols)
                return PlanResult(
                    True, cells, expanded, g_score[index],
                    _elapsed_ms(started),
                )
            row, col = divmod(index, cols)
            base_g = g_score[index]
            for move in self.moves:
                n_row = row + move.d_row
                n_col = col + move.d_col
                if not (0 <= n_row < rows and 0 <= n_col < cols):
                    continue
                n_index = n_row * cols + n_col
                if blocked[n_index] or n_index in closed:
                    continue
                if move.is_diagonal and (
                    blocked[row * cols + n_col] or blocked[n_row * cols + col]
                ):
                    continue
                step = move.cost * 0.5 * (cost[index] + cost[n_index])
                tentative = base_g + step
                if tentative < g_score.get(n_index, math.inf):
                    g_score[n_index] = tentative
                    parent[n_index] = index
                    counter += 1
                    f_score = tentative + weight * heuristic(
                        n_row, n_col, goal_row, goal_col
                    )
                    heapq.heappush(open_heap, (f_score, counter, n_index))

        return PlanResult(False, [], expanded, reason='no path',
                          planning_time_ms=_elapsed_ms(started))


class DijkstraPlanner(AStarPlanner):
    """Uniform-cost search: A* with h(n) = 0."""

    name = 'dijkstra'

    def __init__(self, connectivity: int = 8) -> None:
        """Dijkstra uses no heuristic."""
        super().__init__(connectivity, 'none', 0.0)
        self.heuristic = zero

    def describe(self) -> str:
        """Return e.g. 'dijkstra(8)'."""
        return f'{self.name}({self.connectivity})'


def _reconstruct(parent: dict, index: int, cols: int) -> list[Cell]:
    cells = []
    while index != -1:
        cells.append(divmod(index, cols))
        index = parent[index]
    cells.reverse()
    return cells


def _elapsed_ms(started: float) -> float:
    return (time.perf_counter() - started) * 1000.0
