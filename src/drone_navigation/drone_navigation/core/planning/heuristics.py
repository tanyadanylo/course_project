"""Heuristic functions h(n) for grid search (cells, unit step = 1)."""

from __future__ import annotations

import math
from typing import Callable

Heuristic = Callable[[int, int, int, int], float]

SQRT2 = math.sqrt(2.0)


def manhattan(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """Manhattan distance, admissible for a 4-connected grid."""
    return abs(row - goal_row) + abs(col - goal_col)


def diagonal(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """Diagonal (octile) distance for an 8-connected grid.

    h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy).
    """
    d_row = abs(row - goal_row)
    d_col = abs(col - goal_col)
    return (d_row + d_col) + (SQRT2 - 2.0) * min(d_row, d_col)


def euclidean(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """Straight-line distance."""
    return math.hypot(row - goal_row, col - goal_col)


def zero(row: int, col: int, goal_row: int, goal_col: int) -> float:
    """No heuristic, h(n) = 0 (Dijkstra)."""
    return 0.0


HEURISTICS: dict[str, Heuristic] = {
    'manhattan': manhattan,
    'diagonal': diagonal,
    'euclidean': euclidean,
    'none': zero,
}


def get_heuristic(name: str) -> Heuristic:
    """Return a heuristic by its configuration name."""
    try:
        return HEURISTICS[name]
    except KeyError as error:
        raise ValueError(f'Unknown heuristic: {name}') from error
