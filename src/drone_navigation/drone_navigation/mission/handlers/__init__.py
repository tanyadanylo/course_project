"""State handlers of the mission state machine."""

from .arming import ArmingHandler
from .braking import BrakingHandler
from .climbing import ClimbingHandler
from .following import FollowingHandler
from .handler import StateHandler
from .landing import EmergencyLandingHandler
from .landing import LandingHandler
from .planning import PlanningHandler
from .prearm_check import PrearmCheckHandler
from .setting_guided import SettingGuidedHandler
from .taking_off import TakingOffHandler
from .waiting_for_landing import WaitingForLandingHandler
from .waiting_for_system import WaitingForSystemHandler
from .waypoint_reached import WaypointReachedHandler
from ..state import MissionState


def create_handlers() -> dict[MissionState, StateHandler]:
    """Return a fresh handler per state (handlers keep small local state)."""
    return {
        MissionState.WAITING_FOR_SYSTEM: WaitingForSystemHandler(),
        MissionState.PREARM_CHECK: PrearmCheckHandler(),
        MissionState.SETTING_GUIDED: SettingGuidedHandler(),
        MissionState.ARMING: ArmingHandler(),
        MissionState.TAKING_OFF: TakingOffHandler(),
        MissionState.CLIMBING: ClimbingHandler(),
        MissionState.PLANNING: PlanningHandler(),
        MissionState.FOLLOWING: FollowingHandler(),
        MissionState.BRAKING: BrakingHandler(),
        MissionState.WAYPOINT_REACHED: WaypointReachedHandler(),
        MissionState.LANDING: LandingHandler(),
        MissionState.EMERGENCY_LANDING: EmergencyLandingHandler(),
        MissionState.WAITING_FOR_LANDING: WaitingForLandingHandler(),
    }


__all__ = ['create_handlers', 'StateHandler']
