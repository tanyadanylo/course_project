"""Conversions between ROS 2 messages and core data types."""

from __future__ import annotations

from typing import Sequence

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan

from ..core.geometry import Point2D
from ..core.grid_map import GridMap
from ..core.safety import ScanData


def grid_from_msg(msg: OccupancyGrid) -> GridMap:
    """Convert OccupancyGrid to GridMap (row-major data, origin without rotation)."""
    info = msg.info
    return GridMap.from_flat(
        list(msg.data), info.width, info.height, info.resolution,
        info.origin.position.x, info.origin.position.y)


def scan_from_msg(msg: LaserScan) -> ScanData:
    """Convert LaserScan to ScanData."""
    return ScanData(list(msg.ranges), msg.angle_min, msg.angle_increment,
                    msg.range_min, msg.range_max)


def path_to_msg(points: Sequence[Point2D], frame_id: str, stamp) -> Path:
    """Convert metric points to nav_msgs/Path."""
    msg = Path()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    for point in points:
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = float(point[0])
        pose.pose.position.y = float(point[1])
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg


def points_from_path(msg: Path) -> list[Point2D]:
    """Convert nav_msgs/Path to metric points."""
    return [Point2D(p.pose.position.x, p.pose.position.y) for p in msg.poses]
