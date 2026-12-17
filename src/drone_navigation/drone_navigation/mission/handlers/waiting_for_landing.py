"""WAITING_FOR_LANDING: wait for touchdown, then stop commanding (NFR-4)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class WaitingForLandingHandler(StateHandler):
    """Detects landing by the flight controller status."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Finish when the vehicle no longer flies."""
        landed = ctx.status is not None and (
            not ctx.status.flying or not ctx.status.armed)
        if landed:
            ctx.metrics.landed_time = ctx.now
            ctx.metrics.success = (ctx.metrics.result == 'completed'
                                   and ctx.route.is_complete)
            ctx.event('LANDED', success=ctx.metrics.success)
            ctx.transition(MissionState.FINISHED)
            return
        if ctx.time_in_state > ctx.config.landing_timeout:
            ctx.event('ERROR', reason='landing timeout')
            ctx.metrics.result = 'landing timeout'
            ctx.transition(MissionState.ERROR, reason='landing timeout')
