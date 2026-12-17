"""Shared data of the mission: sensors, core components and runtime state."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import math
from typing import Callable, Optional

from .config import MissionConfig
from .interfaces import MissionOutput
from .interfaces import Pose
from .interfaces import VehicleInterface
from .interfaces import VehicleStatus
from .state import AIRBORNE_STATES
from .state import MissionState
from ..core.geometry import Point2D
from ..core.grid_map import GridMap
from ..core.metrics import MissionMetrics
from ..core.mission_logger import MissionLogger
from ..core.mission_route import MissionRoute
from ..core.path_follower import PathFollower
from ..core.planning.factory import create_planner
from ..core.planning.path_service import PathService
from ..core.planning.planning_grid import PlanningGrid
from ..core.safety import DataWatchdog
from ..core.safety import min_range
from ..core.safety import ObstacleMemory
from ..core.safety import scan_to_points
from ..core.safety import ScanData


@dataclass
class RuntimeState:
    """Values that change while the mission runs."""

    state: MissionState = MissionState.WAITING_FOR_SYSTEM
    state_since: float = 0.0
    request_in_progress: bool = False
    request_started: float = 0.0
    path: list = field(default_factory=list)
    path_reason: str = 'initial'
    replan_pending: bool = False
    last_path_check: float = -math.inf
    leg_started: float = 0.0
    planning_started: Optional[float] = None
    mission_started: Optional[float] = None
    start_altitude: float = 0.0
    command: tuple = (0.0, 0.0)
    last_telemetry: float = -math.inf
    land_attempts: int = 0
    abort_reason: str = ''


class MissionContext:
    """Everything a state handler needs; independent of ROS."""

    def __init__(
        self,
        config: MissionConfig,
        vehicle: VehicleInterface,
        output: MissionOutput,
        clock: Callable[[], float],
        logger: Optional[MissionLogger] = None,
    ) -> None:
        """Create core components from the configuration."""
        self.config = config
        self.vehicle = vehicle
        self.output = output
        self.clock = clock
        self.logger = logger

        self.route = MissionRoute.from_lists(
            config.route_dx, config.route_dy, config.waypoint_tolerance)
        planner = create_planner(config.algorithm, config.connectivity,
                                 config.heuristic, config.heuristic_weight)
        self.path_service = PathService(planner, config.planning_settings())
        self.follower = PathFollower(config.follower_settings())
        self.metrics = MissionMetrics()
        self.memory = ObstacleMemory(0.05)
        self.watchdog = DataWatchdog({
            'pose': config.pose_timeout,
            'scan': config.scan_timeout,
            'map': config.map_timeout,
            'status': config.pose_timeout * 3,
        })

        self.pose: Optional[Pose] = None
        self.velocity: tuple[float, float] = (0.0, 0.0)
        self.scan: Optional[ScanData] = None
        self.grid_map: Optional[GridMap] = None
        self.map_version = 0
        self.memory_version = 0
        self.status: Optional[VehicleStatus] = None
        self.obstacles_ready = not config.wait_for_obstacles
        self.lidar_min: Optional[float] = None
        self.localization_jumps = 0

        self.runtime = RuntimeState(state_since=clock())

    def on_pose(self, pose: Pose) -> None:
        """Store a new pose in the map frame; detect localisation jumps."""
        if self.pose is not None and self.state in AIRBORNE_STATES:
            jump = math.hypot(pose.x - self.pose.x, pose.y - self.pose.y)
            if jump > self.config.max_pose_jump:
                self.localization_jumps += 1
                self.event('LOCALIZATION_JUMP', jump=round(jump, 3),
                           x=round(pose.x, 3), y=round(pose.y, 3))
                self.output.warn(f'Localization jump of {jump:.2f} m')
        self.pose = pose
        self.watchdog.update('pose', self.clock())
        if self.state in AIRBORNE_STATES:
            self.metrics.update_position(pose.xy)

    def on_velocity(self, vx: float, vy: float) -> None:
        """Store a new horizontal velocity estimate."""
        self.velocity = (vx, vy)

    def on_scan(self, scan: ScanData) -> None:
        """Process a LiDAR scan: clearance metric and obstacle memory."""
        self.scan = scan
        self.watchdog.update('scan', self.clock())
        self.lidar_min = min_range(scan)
        if self.state in AIRBORNE_STATES:
            self.metrics.update_clearance(self.lidar_min)
        if self.pose is not None and self.state in AIRBORNE_STATES:
            before = len(self.memory.counts)
            self.memory.add(scan_to_points(
                scan, self.pose.x, self.pose.y, self.pose.yaw,
                self.config.obstacle_memory_range))
            if len(self.memory.counts) != before:
                self.memory_version += 1

    def on_map(self, grid_map: GridMap) -> None:
        """Store a new SLAM map."""
        self.grid_map = grid_map
        self.map_version += 1
        self.watchdog.update('map', self.clock())

    def on_status(self, status: VehicleStatus) -> None:
        """Store a new flight controller status."""
        self.status = status
        self.watchdog.update('status', self.clock())

    @property
    def state(self) -> MissionState:
        """Current state."""
        return self.runtime.state

    @property
    def now(self) -> float:
        """Current time, s."""
        return self.clock()

    @property
    def time_in_state(self) -> float:
        """Seconds since the last transition."""
        return self.now - self.runtime.state_since

    @property
    def position(self) -> Point2D:
        """Return the horizontal coordinates; the pose must exist."""
        return self.pose.xy

    @property
    def speed(self) -> float:
        """Horizontal speed estimate."""
        return math.hypot(*self.velocity)

    def transition(self, state: MissionState, **details) -> None:
        """Change state, reset per-state flags and log the change."""
        previous = self.runtime.state
        self.runtime.state = state
        self.runtime.state_since = self.now
        self.runtime.request_in_progress = False
        if state is MissionState.EMERGENCY_LANDING and not self.runtime.abort_reason:
            self.runtime.abort_reason = str(details.get('reason', 'unknown'))
        self.event('STATE', previous=previous.value, new=state.value, **details)
        self.output.info(f"{previous.value} -> {state.value} {details or ''}")

    def event(self, name: str, **details) -> None:
        """Write a journal event."""
        if self.logger is not None:
            self.logger.event(self.now, self.state.value, name, **details)

    def command_velocity(self, vx: float, vy: float) -> None:
        """Send a horizontal velocity command."""
        self.runtime.command = (vx, vy)
        self.vehicle.send_velocity(vx, vy)

    def stop(self) -> None:
        """Send a zero horizontal velocity."""
        self.command_velocity(0.0, 0.0)

    def start_request(self) -> None:
        """Mark an asynchronous service request as pending."""
        self.runtime.request_in_progress = True
        self.runtime.request_started = self.now

    def request_timed_out(self) -> bool:
        """Check whether the pending request exceeded the service timeout."""
        return (self.runtime.request_in_progress
                and self.now - self.runtime.request_started
                > self.config.service_timeout)

    def planning_grid(self, margin: Optional[float] = None) -> PlanningGrid:
        """Planning grid from SLAM map + confirmed LiDAR hits."""
        include = [self.position] if self.pose is not None else []
        if self.route.current_target is not None:
            include.append(self.route.current_target)
        return self.path_service.build_grid(
            self.grid_map, self.memory.confirmed_points(), include, margin)

    def status_message(self) -> dict:
        """Status for the /mission/status topic."""
        message = {
            'state': self.state.value,
            'waypoint': self.route.current_index,
            'waypoints': len(self.route.offsets),
            'replans': self.metrics.replans,
        }
        if self.pose is not None:
            message.update(x=round(self.pose.x, 3), y=round(self.pose.y, 3),
                           z=round(self.pose.z, 3))
        if self.route.targets:
            message['targets'] = [[round(t.x, 3), round(t.y, 3)]
                                  for t in self.route.targets]
        return message
