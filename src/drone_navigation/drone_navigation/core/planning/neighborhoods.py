"""Neighbourhood models: allowed moves between adjacent cells."""

from __future__ import annotations

import math
from typing import NamedTuple


class Move(NamedTuple):
    """One allowed move: row/column shift and its cost."""

    d_row: int
    d_col: int
    cost: float

    @property
    def is_diagonal(self) -> bool:
        """True for a diagonal transition."""
        return self.d_row != 0 and self.d_col != 0


AXIAL_MOVES = (
    Move(1, 0, 1.0),
    Move(-1, 0, 1.0),
    Move(0, 1, 1.0),
    Move(0, -1, 1.0),
)

DIAGONAL_MOVES = (
    Move(1, 1, math.sqrt(2.0)),
    Move(1, -1, math.sqrt(2.0)),
    Move(-1, 1, math.sqrt(2.0)),
    Move(-1, -1, math.sqrt(2.0)),
)

NEIGHBORHOODS: dict[int, tuple[Move, ...]] = {
    4: AXIAL_MOVES,
    8: AXIAL_MOVES + DIAGONAL_MOVES,
}


def get_moves(connectivity: int) -> tuple[Move, ...]:
    """Return the moves for 4- or 8-connectivity."""
    try:
        return NEIGHBORHOODS[connectivity]
    except KeyError as error:
        raise ValueError(
            f'Connectivity must be 4 or 8, got {connectivity}'
        ) from error
