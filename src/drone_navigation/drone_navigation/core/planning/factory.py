"""Planner factory: maps algorithm codes of Appendix V to planner objects.

Adding a new algorithm means registering a builder here; mission and path
following code depend only on the PathPlanner interface (NFR-8).
"""

from __future__ import annotations

from typing import Callable

from .astar import AStarPlanner
from .astar import DijkstraPlanner
from .planner import PathPlanner

ALGORITHM_CODES: dict[str, dict] = {
    'A': {'algorithm': 'astar', 'heuristic': 'manhattan',
          'connectivity': 4, 'weight': 1.0},
    'B': {'algorithm': 'astar', 'heuristic': 'diagonal',
          'connectivity': 8, 'weight': 1.0},
    'C': {'algorithm': 'weighted_astar', 'heuristic': 'diagonal',
          'connectivity': 8, 'weight': 1.5},
    'D': {'algorithm': 'dijkstra', 'heuristic': 'none',
          'connectivity': 8, 'weight': 0.0},
}

_BUILDERS: dict[str, Callable[..., PathPlanner]] = {
    'astar': lambda connectivity, heuristic, weight: AStarPlanner(
        connectivity, heuristic, 1.0),
    'weighted_astar': lambda connectivity, heuristic, weight: AStarPlanner(
        connectivity, heuristic, weight),
    'dijkstra': lambda connectivity, heuristic, weight: DijkstraPlanner(
        connectivity),
}


def register_algorithm(name: str, builder: Callable[..., PathPlanner]) -> None:
    """Register an additional algorithm builder."""
    _BUILDERS[name] = builder


def create_planner(
    algorithm: str,
    connectivity: int = 8,
    heuristic: str = 'diagonal',
    weight: float = 1.0,
) -> PathPlanner:
    """Create a planner by name ('astar', 'dijkstra', ...) or code A-D."""
    if algorithm in ALGORITHM_CODES:
        spec = ALGORITHM_CODES[algorithm]
        return create_planner(
            spec['algorithm'], spec['connectivity'], spec['heuristic'],
            spec['weight'],
        )
    try:
        builder = _BUILDERS[algorithm]
    except KeyError as error:
        raise ValueError(f'Unknown planning algorithm: {algorithm}') from error
    return builder(connectivity, heuristic, weight)
