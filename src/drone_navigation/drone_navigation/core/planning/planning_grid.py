"""Planning grid: occupied cells inflated by the safety margin."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Optional

import numpy as np

from ..grid_map import Cell
from ..grid_map import GridMap
from ..grid_map import UNKNOWN


def disk_offsets(radius_cells: int) -> list[Cell]:
    """Return integer offsets inside a disk of the given radius."""
    offsets = []
    for d_row in range(-radius_cells, radius_cells + 1):
        for d_col in range(-radius_cells, radius_cells + 1):
            if d_row * d_row + d_col * d_col <= radius_cells * radius_cells:
                offsets.append((d_row, d_col))
    return offsets


def inflate(occupied: np.ndarray, radius_cells: int) -> np.ndarray:
    """Dilate a boolean occupancy mask with a disk structuring element."""
    if radius_cells <= 0:
        return occupied.copy()
    height, width = occupied.shape
    padded = np.zeros(
        (height + 2 * radius_cells, width + 2 * radius_cells), dtype=bool
    )
    padded[radius_cells:radius_cells + height,
           radius_cells:radius_cells + width] = occupied
    result = np.zeros_like(occupied)
    for d_row, d_col in disk_offsets(radius_cells):
        result |= padded[
            radius_cells + d_row:radius_cells + d_row + height,
            radius_cells + d_col:radius_cells + d_col + width,
        ]
    return result


@dataclass
class PlanningGrid:
    """Grid prepared for graph search.

    blocked - cell may not be entered (obstacle or inside safety margin);
    cost - multiplier of the step cost (higher for unknown cells).
    """

    grid: GridMap
    blocked: np.ndarray
    cost: np.ndarray
    occupied: np.ndarray

    @classmethod
    def build(
        cls,
        grid: GridMap,
        safety_margin: float,
        occupied_threshold: int = 65,
        allow_unknown: bool = True,
        unknown_cost: float = 2.0,
    ) -> 'PlanningGrid':
        """Inflate occupied cells by the safety margin."""
        if safety_margin < 0.0:
            raise ValueError('Safety margin must not be negative')
        if unknown_cost < 1.0:
            raise ValueError('Unknown cell cost must be at least 1')
        occupied = grid.data >= occupied_threshold
        radius = int(math.ceil(safety_margin / grid.resolution - 1e-9))
        blocked = inflate(occupied, radius)
        unknown = grid.data == UNKNOWN
        if not allow_unknown:
            blocked |= unknown
        cost = np.ones(grid.data.shape, dtype=np.float64)
        cost[unknown] = unknown_cost
        return cls(grid, blocked, cost, occupied)

    @property
    def shape(self) -> tuple[int, int]:
        """Return the number of rows and columns."""
        return self.blocked.shape

    def contains(self, cell: Cell) -> bool:
        """Check whether a cell lies inside the grid."""
        return self.grid.contains(cell[0], cell[1])

    def is_free(self, cell: Cell) -> bool:
        """Check whether a cell may be entered."""
        return self.contains(cell) and not bool(self.blocked[cell])

    def is_occupied(self, cell: Cell) -> bool:
        """Check whether a cell is an obstacle (not just margin)."""
        return self.contains(cell) and bool(self.occupied[cell])

    def nearest_free(self, cell: Cell, max_radius_cells: int) -> Optional[Cell]:
        """Find the closest free cell by breadth-first search."""
        if self.is_free(cell):
            return cell
        if not self.contains(cell):
            return None
        visited = {cell}
        queue = deque([cell])
        best: Optional[Cell] = None
        best_distance = math.inf
        while queue:
            row, col = queue.popleft()
            for d_row, d_col in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nxt = (row + d_row, col + d_col)
                if nxt in visited or not self.contains(nxt):
                    continue
                dist = math.hypot(nxt[0] - cell[0], nxt[1] - cell[1])
                if dist > max_radius_cells:
                    continue
                visited.add(nxt)
                if self.is_free(nxt):
                    if dist < best_distance:
                        best, best_distance = nxt, dist
                    continue
                queue.append(nxt)
        return best

    def clearance(self, x: float, y: float, max_distance: float) -> float:
        """Distance (m) from a point to the nearest occupied cell."""
        res = self.grid.resolution
        row, col = self.grid.world_to_cell(x, y)
        radius = int(math.ceil(max_distance / res))
        r0, r1 = max(row - radius, 0), min(row + radius + 1, self.shape[0])
        c0, c1 = max(col - radius, 0), min(col + radius + 1, self.shape[1])
        if r0 >= r1 or c0 >= c1:
            return max_distance
        window = self.occupied[r0:r1, c0:c1]
        rows, cols = np.nonzero(window)
        if rows.size == 0:
            return max_distance
        xs = self.grid.origin_x + (cols + c0 + 0.5) * res
        ys = self.grid.origin_y + (rows + r0 + 0.5) * res
        dist = np.hypot(xs - x, ys - y) - res / 2.0
        return float(max(0.0, min(max_distance, dist.min())))
