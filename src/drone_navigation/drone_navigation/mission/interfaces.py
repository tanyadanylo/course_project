"""Interfaces between the mission logic and the outside world.

The ROS 2 node implements them with ArduPilot DDS services and topics; the
offline simulator used in tests implements them with a kinematic model.
"""

from __future__ import annotations

from abc import ABC
from abc import abstractmethod
from dataclasses import dataclass
from typing import Callable, Optional, Sequence

from ..core.geometry import Point2D

# callback(success, message) of an asynchronous vehicle request
ResultCallback = Callable[[bool, str], None]


@dataclass
class VehicleStatus:
    """Flight controller status subset used by the mission."""

    armed: bool = False
    flying: bool = False
    mode: int = -1


@dataclass
class Pose:
    """Drone pose in the map frame."""

    x: float
    y: float
    z: float
    yaw: float

    @property
    def xy(self) -> Point2D:
        """Horizontal position."""
        return Point2D(self.x, self.y)


class VehicleInterface(ABC):
    """Flight controller commands (ArduPilot in GUIDED mode)."""

    GUIDED_MODE = 4
    LAND_MODE = 9

    @abstractmethod
    def services_ready(self) -> bool:
        """Check that all required services are available."""

    @abstractmethod
    def prearm_check(self, callback: ResultCallback) -> None:
        """Run the pre-arm check."""

    @abstractmethod
    def set_mode(self, mode: int, callback: ResultCallback) -> None:
        """Switch the flight mode."""

    @abstractmethod
    def arm(self, callback: ResultCallback) -> None:
        """Arm the motors."""

    @abstractmethod
    def takeoff(self, altitude: float, callback: ResultCallback) -> None:
        """Take off to the altitude (m)."""

    @abstractmethod
    def send_velocity(self, vx: float, vy: float) -> None:
        """Horizontal velocity in the map (ENU) frame, m/s."""


class MissionOutput(ABC):
    """Publishing of mission results for visualisation and other nodes."""

    @abstractmethod
    def publish_path(self, points: Sequence[Point2D]) -> None:
        """Publish the active path."""

    @abstractmethod
    def publish_status(self, status: dict) -> None:
        """Publish the mission status (state, waypoint, position)."""

    @abstractmethod
    def info(self, message: str) -> None:
        """Informational log message."""

    @abstractmethod
    def warn(self, message: str) -> None:
        """Warning log message."""

    @abstractmethod
    def error(self, message: str) -> None:
        """Error log message."""


class NullOutput(MissionOutput):
    """Output that ignores everything (tests)."""

    def __init__(self) -> None:
        """Collect messages for assertions."""
        self.messages: list[str] = []
        self.paths: list[list[Point2D]] = []
        self.last_status: Optional[dict] = None

    def publish_path(self, points):
        """Store the path."""
        self.paths.append(list(points))

    def publish_status(self, status):
        """Store the status."""
        self.last_status = status

    def info(self, message):
        """Store the message."""
        self.messages.append(message)

    def warn(self, message):
        """Store the message."""
        self.messages.append('WARN ' + message)

    def error(self, message):
        """Store the message."""
        self.messages.append('ERROR ' + message)
