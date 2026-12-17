"""FOLLOWING: move along the path (FR-7, FR-9, FR-10)."""

from __future__ import annotations

import math
from typing import Optional, TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState
from ...core.safety import min_range_in_direction

if TYPE_CHECKING:
    from ..context import MissionContext


class FollowingHandler(StateHandler):
    """Sends velocity commands and watches for blocking obstacles."""

    def __init__(self) -> None:
        """Count of localisation jumps already reacted to."""
        self._seen_jumps = 0

    def handle(self, ctx: 'MissionContext') -> None:
        """One control step."""
        config = ctx.config
        position = ctx.position
        if ctx.route.is_reached(position):
            ctx.stop()
            ctx.transition(MissionState.WAYPOINT_REACHED)
            return
        if ctx.now - ctx.runtime.leg_started > config.leg_timeout:
            ctx.event('ERROR', reason='leg timeout',
                      waypoint=ctx.route.current_index + 1)
            ctx.transition(MissionState.EMERGENCY_LANDING, reason='leg timeout')
            return

        if ctx.localization_jumps > self._seen_jumps:
            self._seen_jumps = ctx.localization_jumps
            self._brake(ctx, 'localization jump')
            return
        command = ctx.follower.compute(position)
        front = self.front_distance(ctx, command.vx, command.vy)
        # An obstacle matters only if it is nearer than the rest of the path:
        # a wall behind a control point must not stop the final approach.
        if front is not None and front < config.stop_distance \
                and front < command.remaining:
            self._brake(ctx, 'lidar', distance=round(front, 3))
            return
        if self._path_blocked(ctx):
            self._brake(ctx, 'path blocked')
            return
        ctx.command_velocity(command.vx, command.vy)

    @staticmethod
    def front_distance(
        ctx: 'MissionContext', vx: float, vy: float
    ) -> Optional[float]:
        """Return the LiDAR distance in the direction of motion."""
        if ctx.scan is None or math.hypot(vx, vy) < 1e-3:
            return None
        direction = math.atan2(vy, vx) - ctx.pose.yaw
        return min_range_in_direction(
            ctx.scan, direction, math.radians(ctx.config.stop_cone_deg))

    @staticmethod
    def _path_blocked(ctx: 'MissionContext') -> bool:
        runtime = ctx.runtime
        if ctx.grid_map is None or \
                ctx.now - runtime.last_path_check < ctx.config.path_check_period:
            return False
        runtime.last_path_check = ctx.now
        grid = ctx.planning_grid(ctx.config.check_margin)
        return not ctx.path_service.is_still_valid(
            grid, ctx.position, runtime.path, ctx.follower.next_index)

    @staticmethod
    def _brake(ctx: 'MissionContext', reason: str, **details) -> None:
        ctx.stop()
        ctx.event('BLOCKED', reason=reason,
                  waypoint=ctx.route.current_index + 1, **details)
        ctx.output.warn(f'Path blocked ({reason}), braking and replanning')
        ctx.metrics.add_leg_length(ctx.follower.progress_length(ctx.position))
        ctx.follower.clear()
        ctx.runtime.replan_pending = True
        ctx.runtime.path_reason = reason
        ctx.transition(MissionState.BRAKING, reason=reason)
