"""Wall geometry read from a Gazebo SDF world.

Used to validate test obstacles and adjusted waypoints against the real
walls before a flight, and for offline tests. The mission itself plans
only on the SLAM map.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable
import xml.etree.ElementTree as ET

import numpy as np

from .grid_map import FREE
from .grid_map import GridMap
from .grid_map import OCCUPIED


@dataclass(frozen=True)
class Rect:
    """Axis-aligned rectangle in the world frame."""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def distance(self, x: float, y: float) -> float:
        """Distance from a point to the rectangle (0 inside)."""
        dx = max(self.x_min - x, 0.0, x - self.x_max)
        dy = max(self.y_min - y, 0.0, y - self.y_max)
        return math.hypot(dx, dy)


def _pose(text: str, degrees: bool) -> tuple[float, float, float]:
    values = [float(v) for v in text.split()]
    yaw = math.radians(values[5]) if degrees else values[5]
    return values[0], values[1], yaw


def load_walls(sdf_path: str, model_name: str = 'maze') -> list[Rect]:
    """Read box collisions of the given model as axis-aligned rectangles."""
    root = ET.parse(sdf_path).getroot()
    walls = []
    for model in root.iter('model'):
        if model.get('name') != model_name:
            continue
        for link in model.iter('link'):
            pose = link.find('pose')
            collision = link.find('collision')
            if pose is None or collision is None:
                continue
            size = collision.find('geometry/box/size')
            if size is None:
                continue
            lx, ly, yaw = _pose(pose.text, pose.get('degrees') == 'true')
            c_pose = collision.find('pose')
            cx, cy, _ = _pose(c_pose.text, False) if c_pose is not None else (0, 0, 0)
            sx, sy, _ = (float(v) for v in size.text.split())
            wx = lx + cx * math.cos(yaw) - cy * math.sin(yaw)
            wy = ly + cx * math.sin(yaw) + cy * math.cos(yaw)
            if abs(math.sin(yaw)) > 0.5:
                sx, sy = sy, sx
            walls.append(Rect(link.get('name'), wx - sx / 2, wx + sx / 2,
                              wy - sy / 2, wy + sy / 2))
    return walls


def nearest_wall(walls: Iterable[Rect], x: float, y: float) -> tuple[str, float]:
    """Name of and distance to the closest wall."""
    best = min(walls, key=lambda wall: wall.distance(x, y))
    return best.name, best.distance(x, y)


def rasterize(
    walls: Iterable[Rect],
    resolution: float = 0.05,
    bounds: tuple[float, float, float, float] = (-11.0, 11.0, -11.0, 11.0),
) -> GridMap:
    """Ground-truth occupancy grid (used in tests and offline analysis)."""
    x0, x1, y0, y1 = bounds
    width = int(math.ceil((x1 - x0) / resolution))
    height = int(math.ceil((y1 - y0) / resolution))
    data = np.full((height, width), FREE, dtype=np.int16)
    xs = x0 + (np.arange(width) + 0.5) * resolution
    ys = y0 + (np.arange(height) + 0.5) * resolution
    for wall in walls:
        cols = (xs >= wall.x_min - resolution / 2) & (xs <= wall.x_max + resolution / 2)
        rows = (ys >= wall.y_min - resolution / 2) & (ys <= wall.y_max + resolution / 2)
        data[np.ix_(rows, cols)] = OCCUPIED
    return GridMap(data, resolution, x0, y0)
