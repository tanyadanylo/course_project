"""Mission configuration loaded from ROS 2 parameters (NFR-2)."""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
from dataclasses import fields
from typing import Any, Callable

from ..core.path_follower import FollowerSettings
from ..core.planning.path_processing import SmoothingMode
from ..core.planning.path_service import PlanningSettings

MIN_SAFETY_MARGIN = 0.3
SPEED_RANGE = (0.3, 1.0)


@dataclass
class MissionConfig:
    """All tunable values of the mission. Defaults match variant 6."""

    route_id: str = 'R06'
    route_dx: list = field(default_factory=lambda: [5.2, 7.8, 8.2, 5.8, 4.7])
    route_dy: list = field(default_factory=lambda: [0.2, -0.1, 0.8, 1.4, 0.5])
    waypoint_tolerance: float = 0.20

    algorithm: str = 'B'
    connectivity: int = 8
    heuristic: str = 'diagonal'
    heuristic_weight: float = 1.0

    safety_margin: float = 0.5
    check_margin: float = 0.3
    allow_unknown: bool = True
    unknown_cost: float = 2.0
    smoothing_mode: str = 'until_stable'
    goal_search_radius: float = 0.4

    max_speed: float = 0.7
    min_speed: float = 0.08
    approach_gain: float = 0.8
    lookahead: float = 0.35
    corner_speed: float = 0.3

    takeoff_altitude: float = 2.0
    control_period: float = 0.1
    settle_speed: float = 0.10
    settle_time: float = 2.0
    brake_time: float = 2.0
    path_check_period: float = 0.5

    stop_distance: float = 0.45
    critical_distance: float = 0.25
    stop_cone_deg: float = 35.0
    obstacle_memory_range: float = 6.0
    max_pose_jump: float = 0.8

    system_timeout: float = 120.0
    service_timeout: float = 15.0
    takeoff_timeout: float = 40.0
    leg_timeout: float = 240.0
    replan_timeout: float = 15.0
    mission_timeout: float = 1200.0
    landing_timeout: float = 60.0
    pose_timeout: float = 1.0
    scan_timeout: float = 2.0
    map_timeout: float = 10.0

    wait_for_obstacles: bool = False
    check_only: bool = False
    log_dir: str = '~/course_project_v6/runs'
    run_name: str = 'mission'

    def validate(self) -> None:
        """Reject values outside the limits of the methodology."""
        if len(self.route_dx) != len(self.route_dy):
            raise ValueError('route_dx and route_dy must have equal length')
        if self.safety_margin < MIN_SAFETY_MARGIN:
            raise ValueError(
                f'safety_margin must be >= {MIN_SAFETY_MARGIN} m')
        if not SPEED_RANGE[0] <= self.max_speed <= SPEED_RANGE[1]:
            raise ValueError('max_speed must be within 0.3..1.0 m/s')
        if self.waypoint_tolerance <= 0.0:
            raise ValueError('waypoint_tolerance must be positive')
        if self.check_margin > self.safety_margin:
            raise ValueError('check_margin must not exceed safety_margin')
        if self.takeoff_altitude <= 0.5:
            raise ValueError('takeoff_altitude must exceed 0.5 m')
        SmoothingMode.parse(self.smoothing_mode)

    def planning_settings(self) -> PlanningSettings:
        """Return settings for the path service."""
        return PlanningSettings(
            safety_margin=self.safety_margin,
            check_margin=self.check_margin,
            allow_unknown=self.allow_unknown,
            unknown_cost=self.unknown_cost,
            smoothing=SmoothingMode.parse(self.smoothing_mode),
            goal_search_radius=self.goal_search_radius,
        )

    def follower_settings(self) -> FollowerSettings:
        """Return settings for the path follower."""
        return FollowerSettings(
            max_speed=self.max_speed,
            min_speed=self.min_speed,
            approach_gain=self.approach_gain,
            lookahead=self.lookahead,
            corner_speed=min(self.corner_speed, self.max_speed),
        )

    @classmethod
    def defaults(cls) -> dict[str, Any]:
        """Return name -> default value, used to declare ROS parameters."""
        instance = cls()
        return {f.name: getattr(instance, f.name) for f in fields(cls)}

    @classmethod
    def from_getter(cls, getter: Callable[[str], Any]) -> 'MissionConfig':
        """Build from a parameter getter and validate."""
        values = {}
        for f in fields(cls):
            value = getter(f.name)
            default = getattr(cls(), f.name)
            if isinstance(default, list):
                value = [float(v) for v in value]
            elif isinstance(default, bool):
                value = bool(value)
            elif isinstance(default, int):
                value = int(value)
            elif isinstance(default, float):
                value = float(value)
            values[f.name] = value
        config = cls(**values)
        config.validate()
        return config
