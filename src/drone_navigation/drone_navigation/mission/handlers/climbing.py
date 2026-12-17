"""CLIMBING: wait for the takeoff altitude."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class ClimbingHandler(StateHandler):
    """Waits until the altitude is reached and the drone hovers."""

    ALTITUDE_MARGIN = 0.15

    def handle(self, ctx: 'MissionContext') -> None:
        """Check altitude and takeoff timeout."""
        if ctx.time_in_state > ctx.config.takeoff_timeout:
            ctx.event('ERROR', reason='takeoff timeout')
            ctx.transition(MissionState.EMERGENCY_LANDING,
                           reason='takeoff timeout')
            return
        climbed = ctx.pose.z - ctx.runtime.start_altitude
        if climbed >= ctx.config.takeoff_altitude - self.ALTITUDE_MARGIN:
            ctx.event('ALTITUDE_REACHED', altitude=round(climbed, 2))
            ctx.runtime.leg_started = ctx.now
            ctx.transition(MissionState.PLANNING)
