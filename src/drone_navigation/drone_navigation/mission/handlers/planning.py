"""PLANNING: build a path to the current waypoint (FR-6, FR-9).

The drone hovers (zero velocity) while the planner works. If no path is
found, planning is retried on newer maps until replan_timeout expires;
then the mission is terminated safely (FR-12).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from .handler import StateHandler
from ..state import MissionState

if TYPE_CHECKING:
    from ..context import MissionContext


class PlanningHandler(StateHandler):
    """Plans once per attempt; attempts are spaced by RETRY_PERIOD."""

    RETRY_PERIOD = 1.0

    def __init__(self) -> None:
        """Time of the next allowed attempt."""
        self._next_attempt = 0.0

    def handle(self, ctx: 'MissionContext') -> None:
        """Plan and switch to FOLLOWING on success."""
        ctx.stop()
        runtime = ctx.runtime
        if runtime.planning_started is None:
            runtime.planning_started = ctx.now
            self._next_attempt = ctx.now
        if ctx.now < self._next_attempt:
            return
        self._next_attempt = ctx.now + self.RETRY_PERIOD

        target = ctx.route.current_target
        grid = ctx.planning_grid()
        planned = ctx.path_service.plan(grid, ctx.position, target)
        if not planned.points:
            ctx.event('PLAN_FAILED', waypoint=ctx.route.current_index + 1,
                      reason=planned.raw.reason,
                      expanded=planned.raw.expanded)
            ctx.output.warn(f'No path to waypoint '
                            f'{ctx.route.current_index + 1}: {planned.raw.reason}')
            if ctx.now - runtime.planning_started > ctx.config.replan_timeout:
                ctx.event('ERROR', reason='no path within replan_timeout')
                ctx.transition(MissionState.EMERGENCY_LANDING,
                               reason='no path')
            return

        stats = planned.as_dict()
        is_replan = runtime.replan_pending
        ctx.metrics.add_plan(stats, is_replan)
        runtime.path = planned.points
        ctx.follower.set_path(planned.points)
        ctx.output.publish_path(planned.points)
        if ctx.logger is not None:
            ctx.logger.path(ctx.now, ctx.route.current_index + 1,
                            planned.points, stats, runtime.path_reason)
        ctx.event('RESUMED' if is_replan else 'PLAN',
                  waypoint=ctx.route.current_index + 1,
                  reason=runtime.path_reason, notes=planned.notes, **stats)
        runtime.replan_pending = False
        runtime.planning_started = None
        runtime.last_path_check = ctx.now
        ctx.transition(MissionState.FOLLOWING)
