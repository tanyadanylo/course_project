"""Occupancy grid independent of ROS messages.

Cell values follow nav_msgs/OccupancyGrid: 0 - free, 100 - occupied,
-1 - unknown. Cells are addressed as (row, col), row grows with y.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Sequence

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1

Cell = tuple[int, int]


@dataclass
class GridMap:
    """Occupancy grid with metric georeference."""

    data: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float

    def __post_init__(self) -> None:
        """Validate the grid parameters."""
        if self.data.ndim != 2:
            raise ValueError('Grid data must be two-dimensional')
        if not self.resolution > 0.0:
            raise ValueError('Grid resolution must be positive')
        self.data = np.asarray(self.data, dtype=np.int16)

    @classmethod
    def from_flat(
        cls,
        values: Sequence[int],
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> 'GridMap':
        """Build a map from a row-major list (OccupancyGrid.data layout)."""
        if len(values) != width * height:
            raise ValueError('Data length does not match width * height')
        array = np.asarray(values, dtype=np.int16).reshape(height, width)
        return cls(array, resolution, origin_x, origin_y)

    @classmethod
    def empty(
        cls,
        width: int,
        height: int,
        resolution: float,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        value: int = FREE,
    ) -> 'GridMap':
        """Create a grid filled with one value."""
        data = np.full((height, width), value, dtype=np.int16)
        return cls(data, resolution, origin_x, origin_y)

    @property
    def height(self) -> int:
        """Number of rows."""
        return int(self.data.shape[0])

    @property
    def width(self) -> int:
        """Number of columns."""
        return int(self.data.shape[1])

    def world_to_cell(self, x: float, y: float) -> Cell:
        """Formulas (5), (6): col = floor((x - ox)/res), row likewise."""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, row: int, col: int) -> tuple[float, float]:
        """Return the metric centre of a cell."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains(self, row: int, col: int) -> bool:
        """Check whether a cell index lies inside the grid."""
        return 0 <= row < self.height and 0 <= col < self.width

    def value(self, row: int, col: int) -> int:
        """Return the cell value; cells outside the grid are unknown."""
        if not self.contains(row, col):
            return UNKNOWN
        return int(self.data[row, col])

    def copy(self) -> 'GridMap':
        """Return a deep copy."""
        return GridMap(
            self.data.copy(), self.resolution, self.origin_x, self.origin_y
        )

    def padded_to_include(
        self, points: Iterable[Sequence[float]], margin: float
    ) -> 'GridMap':
        """Return a copy enlarged with unknown cells to contain the points.

        SLAM maps cover only the explored area, while a waypoint can lie
        outside it. Planning through unknown space needs those cells.
        """
        points = list(points)
        if not points:
            return self.copy()
        min_x = min(min(p[0] for p in points) - margin, self.origin_x)
        min_y = min(min(p[1] for p in points) - margin, self.origin_y)
        max_x = max(
            max(p[0] for p in points) + margin,
            self.origin_x + self.width * self.resolution,
        )
        max_y = max(
            max(p[1] for p in points) + margin,
            self.origin_y + self.height * self.resolution,
        )
        shift_cols = int(math.ceil((self.origin_x - min_x) / self.resolution))
        shift_rows = int(math.ceil((self.origin_y - min_y) / self.resolution))
        new_origin_x = self.origin_x - shift_cols * self.resolution
        new_origin_y = self.origin_y - shift_rows * self.resolution
        new_width = int(math.ceil((max_x - new_origin_x) / self.resolution))
        new_height = int(math.ceil((max_y - new_origin_y) / self.resolution))
        data = np.full((new_height, new_width), UNKNOWN, dtype=np.int16)
        data[
            shift_rows:shift_rows + self.height,
            shift_cols:shift_cols + self.width,
        ] = self.data
        return GridMap(data, self.resolution, new_origin_x, new_origin_y)

    def mark_points(
        self, points: Iterable[Sequence[float]], value: int = OCCUPIED
    ) -> int:
        """Set the cells containing the given points; return the count."""
        changed = 0
        for x, y in points:
            row, col = self.world_to_cell(x, y)
            if self.contains(row, col) and self.data[row, col] != value:
                self.data[row, col] = value
                changed += 1
        return changed
