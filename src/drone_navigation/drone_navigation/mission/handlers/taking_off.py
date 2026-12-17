"""TAKING_OFF: takeoff request (FR-2)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class TakingOffHandler(StateHandler):
    """Sends the takeoff request and starts the mission clock."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Send the request once per state entry."""
        if ctx.runtime.request_in_progress:
            if ctx.request_timed_out():
                ctx.transition(MissionState.EMERGENCY_LANDING,
                               reason='takeoff request timeout')
            return
        ctx.start_request()
        ctx.metrics.takeoff_time = ctx.now
        ctx.runtime.mission_started = ctx.now
        ctx.vehicle.takeoff(ctx.config.takeoff_altitude,
                            lambda ok, msg: self._done(ctx, ok, msg))

    def _done(self, ctx: 'MissionContext', ok: bool, message: str) -> None:
        ctx.runtime.request_in_progress = False
        if ctx.state is not MissionState.TAKING_OFF:
            return
        if ok:
            ctx.event('TAKEOFF', altitude=ctx.config.takeoff_altitude)
            ctx.transition(MissionState.CLIMBING)
        else:
            ctx.event('ERROR', reason='takeoff rejected', message=message)
            ctx.transition(MissionState.EMERGENCY_LANDING,
                           reason='takeoff rejected')
