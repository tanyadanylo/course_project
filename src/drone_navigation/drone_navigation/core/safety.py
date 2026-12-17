"""Safety checks: data freshness and LiDAR obstacle distances."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Sequence

from .geometry import normalize_angle
from .geometry import Point2D


@dataclass
class ScanData:
    """Minimal LiDAR scan description independent of ROS messages."""

    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def valid(self) -> Iterable[tuple[float, float]]:
        """Yield (angle, range) pairs with finite in-range values."""
        for i, value in enumerate(self.ranges):
            if math.isfinite(value) and self.range_min <= value <= self.range_max:
                yield self.angle_min + i * self.angle_increment, value


def min_range(scan: ScanData) -> Optional[float]:
    """Smallest valid LiDAR value (Table 7: minimal distance)."""
    values = [value for _, value in scan.valid()]
    return min(values) if values else None


def min_range_in_direction(
    scan: ScanData, direction_body: float, half_width: float
) -> Optional[float]:
    """Smallest valid range inside a cone around a body-frame direction."""
    best = None
    for angle, value in scan.valid():
        if abs(normalize_angle(angle - direction_body)) <= half_width:
            if best is None or value < best:
                best = value
    return best


def scan_to_points(
    scan: ScanData, pose_x: float, pose_y: float, yaw: float,
    max_range: float,
) -> list[Point2D]:
    """Project LiDAR hits to the map frame (sensor at the body origin)."""
    points = []
    for angle, value in scan.valid():
        if value > max_range:
            continue
        heading = yaw + angle
        points.append(Point2D(pose_x + value * math.cos(heading),
                              pose_y + value * math.sin(heading)))
    return points


class DataWatchdog:
    """Tracks the age of critical data streams (FR-12)."""

    def __init__(self, timeouts: dict[str, float]) -> None:
        """Create a watchdog with a timeout per stream name."""
        self.timeouts = dict(timeouts)
        self.stamps: dict[str, float] = {}

    def update(self, name: str, now: float) -> None:
        """Register a new message of a stream."""
        self.stamps[name] = now

    def missing(self, now: float, names=None) -> list[str]:
        """Streams never received or older than their timeout."""
        stale = []
        for name, timeout in self.timeouts.items():
            if names is not None and name not in names:
                continue
            stamp = self.stamps.get(name)
            if stamp is None or now - stamp > timeout:
                stale.append(name)
        return stale

    def all_fresh(self, now: float) -> bool:
        """Check that every stream is fresh."""
        return not self.missing(now)


class ObstacleMemory:
    """Accumulates LiDAR hits that were seen repeatedly.

    A newly appeared obstacle is visible in the scan before SLAM publishes
    an updated map, so confirmed hits are added to the planning grid.
    """

    def __init__(self, resolution: float, confirmations: int = 2) -> None:
        """Hits are binned into cells of the map resolution."""
        self.resolution = resolution
        self.confirmations = confirmations
        self.counts: dict[tuple[int, int], int] = {}

    def add(self, points: Iterable[Point2D]) -> None:
        """Count hits per cell for one scan."""
        seen = set()
        for point in points:
            key = (math.floor(point[0] / self.resolution),
                   math.floor(point[1] / self.resolution))
            if key not in seen:
                seen.add(key)
                self.counts[key] = self.counts.get(key, 0) + 1

    def confirmed_points(self) -> list[Point2D]:
        """Centres of cells hit at least `confirmations` times."""
        res = self.resolution
        return [Point2D((kx + 0.5) * res, (ky + 0.5) * res)
                for (kx, ky), count in self.counts.items()
                if count >= self.confirmations]
