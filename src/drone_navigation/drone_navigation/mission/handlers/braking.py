"""BRAKING: stop horizontal motion before replanning (section 8.4)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState
from ...core.safety import min_range

if TYPE_CHECKING:
    from ..context import MissionContext


class BrakingHandler(StateHandler):
    """Holds zero velocity until the drone stops, then replans."""

    def handle(self, ctx: 'MissionContext') -> None:
        """Wait for a stop (or brake_time) and go to PLANNING."""
        ctx.stop()
        closest = min_range(ctx.scan) if ctx.scan is not None else None
        if closest is not None and closest < ctx.config.critical_distance:
            ctx.event('ERROR', reason='critical obstacle distance',
                      distance=round(closest, 3))
            ctx.transition(MissionState.EMERGENCY_LANDING,
                           reason='critical distance')
            return
        if ctx.speed <= ctx.config.settle_speed \
                or ctx.time_in_state >= ctx.config.brake_time:
            ctx.event('BRAKING_DONE', speed=round(ctx.speed, 3))
            ctx.transition(MissionState.PLANNING)
