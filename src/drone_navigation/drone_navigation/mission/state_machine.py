"""Mission state machine: global safety checks + per-state handlers."""

from __future__ import annotations

from typing import Optional

from .context import MissionContext
from .handlers import create_handlers
from .state import AIRBORNE_STATES
from .state import MissionState
from .state import TERMINAL_STATES

TELEMETRY_PERIOD = 0.2
DISARM_GRACE = 3.0
# The SLAM map is required before takeoff; in flight LiDAR hits cover
# obstacles, so only these streams abort the mission when lost.
FLIGHT_CRITICAL = ('pose', 'scan', 'status')


class MissionStateMachine:
    """Calls the handler of the current state every control period."""

    def __init__(self, ctx: MissionContext) -> None:
        """Create handlers for the context."""
        self.ctx = ctx
        self.handlers = create_handlers()
        self.summary_written = False

    @property
    def finished(self) -> bool:
        """True in FINISHED or ERROR."""
        return self.ctx.state in TERMINAL_STATES

    def step(self) -> None:
        """Run one control period."""
        ctx = self.ctx
        if self.finished:
            self.finalize()
            return
        reason = self.safety_violation()
        if reason is not None:
            self._abort(reason)
        if not self.finished:
            handler = self.handlers.get(ctx.state)
            if handler is not None:
                handler.handle(ctx)
        self._record()
        if self.finished:
            self.finalize()

    def safety_violation(self) -> Optional[str]:
        """Return the reason of a mission-level safety violation."""
        ctx = self.ctx
        state = ctx.state
        flying_states = AIRBORNE_STATES | {MissionState.LANDING,
                                           MissionState.EMERGENCY_LANDING,
                                           MissionState.WAITING_FOR_LANDING}
        if state not in flying_states:
            return None
        if (ctx.status is not None and not ctx.status.armed
                and state in AIRBORNE_STATES
                and ctx.runtime.mission_started is not None
                and ctx.now - ctx.runtime.mission_started > DISARM_GRACE):
            return 'unexpected disarm'
        if state in AIRBORNE_STATES:
            missing = ctx.watchdog.missing(ctx.now, FLIGHT_CRITICAL)
            if missing:
                return 'lost data: ' + ', '.join(missing)
            started = ctx.runtime.mission_started
            if started is not None and \
                    ctx.now - started > ctx.config.mission_timeout:
                return 'mission timeout'
        return None

    def _abort(self, reason: str) -> None:
        ctx = self.ctx
        ctx.event('ERROR', reason=reason)
        ctx.output.error(f'Safety: {reason}')
        if reason == 'unexpected disarm':
            ctx.metrics.result = 'disarmed'
            ctx.transition(MissionState.ERROR, reason=reason)
        else:
            ctx.transition(MissionState.EMERGENCY_LANDING, reason=reason)

    def _record(self) -> None:
        ctx = self.ctx
        if ctx.now - ctx.runtime.last_telemetry < TELEMETRY_PERIOD:
            return
        ctx.runtime.last_telemetry = ctx.now
        ctx.output.publish_status(ctx.status_message())
        if ctx.logger is not None and ctx.pose is not None:
            vx, vy = ctx.runtime.command
            ctx.logger.telemetry(ctx.now, ctx.pose.x, ctx.pose.y, ctx.pose.z,
                                 vx, vy, ctx.lidar_min, ctx.state.value)

    def finalize(self) -> None:
        """Write the summary once and close the journal."""
        if self.summary_written:
            return
        self.summary_written = True
        ctx = self.ctx
        summary = ctx.metrics.summary()
        summary.update({
            'final_state': ctx.state.value,
            'route_id': ctx.config.route_id,
            'smoothing_mode': ctx.config.smoothing_mode,
            'safety_margin': ctx.config.safety_margin,
            'max_speed': ctx.config.max_speed,
            'waypoint_tolerance': ctx.config.waypoint_tolerance,
            'planner': ctx.path_service.planner.describe(),
            'localization_jumps': ctx.localization_jumps,
            'targets': [[round(t.x, 3), round(t.y, 3)]
                        for t in ctx.route.targets],
            'waypoints': [
                {'index': r.index + 1,
                 'target': [round(r.target.x, 3), round(r.target.y, 3)],
                 'actual': [round(r.actual.x, 3), round(r.actual.y, 3)],
                 'error_m': round(r.error, 3)}
                for r in ctx.route.results],
        })
        if ctx.logger is not None:
            ctx.logger.write_json('summary.json', summary)
            ctx.logger.close()
        ctx.output.info('Mission summary: ' + str(summary))
