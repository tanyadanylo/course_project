"""WAYPOINT_REACHED: stop, record the error and switch the target (FR-8)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState
from ...core.geometry import path_length

if TYPE_CHECKING:
    from ..context import MissionContext


class WaypointReachedHandler(StateHandler):
    """Publishes zero velocity, waits to settle, records the result."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Confirm the waypoint after the drone has settled."""
        ctx.stop()
        settled = ctx.speed <= ctx.config.settle_speed and ctx.time_in_state >= 0.5
        if not settled and ctx.time_in_state < ctx.config.settle_time:
            return
        index = ctx.route.current_index
        planned = ctx.runtime.path
        if planned:
            ctx.metrics.add_leg_length(path_length(planned))
        result = ctx.route.confirm(ctx.position, ctx.now)
        ctx.metrics.waypoint_errors.append(result.error)
        ctx.event('WAYPOINT', index=index + 1,
                  target=[round(result.target.x, 3), round(result.target.y, 3)],
                  actual=[round(result.actual.x, 3), round(result.actual.y, 3)],
                  error=round(result.error, 3))
        ctx.output.info(
            f'Waypoint {index + 1} reached: target ({result.target.x:.2f}, '
            f'{result.target.y:.2f}), actual ({result.actual.x:.2f}, '
            f'{result.actual.y:.2f}), error {result.error:.3f} m')
        ctx.follower.clear()
        ctx.runtime.path = []
        ctx.runtime.path_reason = 'next waypoint'
        if ctx.route.is_complete:
            ctx.transition(MissionState.LANDING, reason='route complete')
        else:
            ctx.runtime.leg_started = ctx.now
            ctx.transition(MissionState.PLANNING)
