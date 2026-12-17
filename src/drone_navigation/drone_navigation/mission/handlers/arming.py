"""ARMING: arm the motors (FR-2)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class ArmingHandler(StateHandler):
    """Requests arming; a rejection is a mission error."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Send the request once per state entry."""
        if ctx.runtime.request_in_progress:
            if ctx.request_timed_out():
                ctx.transition(MissionState.ERROR, reason='arming timeout')
            return
        ctx.start_request()
        ctx.vehicle.arm(lambda ok, msg: self._done(ctx, ok, msg))

    def _done(self, ctx: 'MissionContext', ok: bool, message: str) -> None:
        ctx.runtime.request_in_progress = False
        if ctx.state is not MissionState.ARMING:
            return
        if ok:
            ctx.event('ARMED')
            ctx.transition(MissionState.TAKING_OFF)
        else:
            ctx.event('ERROR', reason='arming rejected', message=message)
            ctx.transition(MissionState.ERROR, reason='arming rejected')
