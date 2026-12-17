"""LANDING and EMERGENCY_LANDING: switch to LAND mode (FR-11, FR-12)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class LandingHandler(StateHandler):
    """Requests LAND mode, retrying a limited number of times."""

    MAX_ATTEMPTS = 3
    emergency = False

    def handle(self, ctx: 'MissionContext') -> None:
        """Hold position and request LAND mode."""
        ctx.stop()
        if ctx.runtime.request_in_progress:
            if ctx.request_timed_out():
                ctx.runtime.request_in_progress = False
            return
        if ctx.runtime.land_attempts >= self.MAX_ATTEMPTS:
            ctx.event('ERROR', reason='LAND mode rejected')
            ctx.transition(MissionState.ERROR, reason='LAND rejected')
            return
        ctx.runtime.land_attempts += 1
        ctx.start_request()
        ctx.vehicle.set_mode(ctx.vehicle.LAND_MODE,
                             lambda ok, msg: self._done(ctx, ok, msg))

    def _done(self, ctx: 'MissionContext', ok: bool, message: str) -> None:
        ctx.runtime.request_in_progress = False
        if not ok:
            ctx.output.warn(f'LAND mode rejected: {message}')
            return
        ctx.metrics.result = (f'aborted: {ctx.runtime.abort_reason}'
                              if self.emergency else 'completed')
        ctx.event('LAND', emergency=self.emergency)
        ctx.transition(MissionState.WAITING_FOR_LANDING)


class EmergencyLandingHandler(LandingHandler):
    """Safe termination: stop and land where the drone is."""

    emergency = True
