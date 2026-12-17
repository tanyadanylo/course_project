"""WAITING_FOR_SYSTEM: readiness of ArduPilot, topics, TF and map (FR-1)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class WaitingForSystemHandler(StateHandler):
    """Waits for every data stream and service, then anchors the route."""

    def __init__(self) -> None:
        """Remember the last reported list of missing items."""
        self._last_missing: list[str] = []

    def missing_items(self, ctx: 'MissionContext') -> list[str]:
        """Names of the items that are not ready yet."""
        missing = ctx.watchdog.missing(ctx.now)
        if not ctx.vehicle.services_ready():
            missing.append('services')
        if not ctx.obstacles_ready:
            missing.append('static obstacles')
        return missing

    def handle(self, ctx: 'MissionContext') -> None:
        """Check readiness and time out after system_timeout."""
        missing = self.missing_items(ctx)
        if missing:
            if missing != self._last_missing:
                ctx.output.info('Waiting for: ' + ', '.join(missing))
                self._last_missing = missing
            if ctx.time_in_state > ctx.config.system_timeout:
                ctx.event('ERROR', reason='system not ready', missing=missing)
                ctx.transition(MissionState.ERROR, reason='system timeout')
            return
        start = ctx.position
        ctx.route.anchor(start)
        ctx.runtime.start_altitude = ctx.pose.z
        ctx.event('READY', start=[round(start.x, 3), round(start.y, 3)],
                  targets=[[round(t.x, 3), round(t.y, 3)]
                           for t in ctx.route.targets])
        ctx.output.info(
            f'System ready, start ({start.x:.2f}, {start.y:.2f}), targets: '
            + ', '.join(f'({t.x:.2f}, {t.y:.2f})' for t in ctx.route.targets))
        if ctx.config.check_only:
            ctx.metrics.result = 'system check passed'
            ctx.metrics.success = True
            ctx.event('CHECK_ONLY_DONE')
            ctx.transition(MissionState.FINISHED, reason='check only (T1)')
            return
        ctx.transition(MissionState.PREARM_CHECK)
