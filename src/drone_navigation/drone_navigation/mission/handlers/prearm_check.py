"""PREARM_CHECK: ArduPilot pre-arm check."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class PrearmCheckHandler(StateHandler):
    """Repeats the pre-arm check until it passes or times out."""

    RETRY_PERIOD = 2.0

    def __init__(self) -> None:
        """Time of the next allowed attempt."""
        self._next_attempt = 0.0

    def handle(self, ctx: 'MissionContext') -> None:
        """Send the request when none is pending."""
        if ctx.runtime.request_in_progress:
            if ctx.request_timed_out():
                ctx.runtime.request_in_progress = False
            return
        if ctx.time_in_state > ctx.config.system_timeout:
            ctx.transition(MissionState.ERROR, reason='pre-arm timeout')
            return
        if ctx.now < self._next_attempt:
            return
        self._next_attempt = ctx.now + self.RETRY_PERIOD
        ctx.start_request()
        ctx.vehicle.prearm_check(lambda ok, msg: self._done(ctx, ok, msg))

    def _done(self, ctx: 'MissionContext', ok: bool, message: str) -> None:
        ctx.runtime.request_in_progress = False
        if ctx.state is not MissionState.PREARM_CHECK:
            return
        if ok:
            ctx.event('PREARM_OK', message=message)
            ctx.transition(MissionState.SETTING_GUIDED)
        else:
            ctx.output.warn(f'Pre-arm check failed: {message}')
