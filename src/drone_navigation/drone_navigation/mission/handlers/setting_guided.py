"""SETTING_GUIDED: switch ArduPilot to GUIDED mode (FR-2)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class SettingGuidedHandler(StateHandler):
    """Requests GUIDED mode; a rejection is a mission error."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Send the request once per state entry."""
        if ctx.runtime.request_in_progress:
            if ctx.request_timed_out():
                ctx.transition(MissionState.ERROR, reason='mode switch timeout')
            return
        ctx.start_request()
        ctx.vehicle.set_mode(ctx.vehicle.GUIDED_MODE,
                             lambda ok, msg: self._done(ctx, ok, msg))

    def _done(self, ctx: 'MissionContext', ok: bool, message: str) -> None:
        ctx.runtime.request_in_progress = False
        if ctx.state is not MissionState.SETTING_GUIDED:
            return
        if ok:
            ctx.event('GUIDED')
            ctx.transition(MissionState.ARMING)
        else:
            ctx.event('ERROR', reason='GUIDED rejected', message=message)
            ctx.transition(MissionState.ERROR, reason='GUIDED rejected')
