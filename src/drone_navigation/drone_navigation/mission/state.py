"""States of the mission state machine."""

from enum import Enum


class MissionState(Enum):
    """Mission states; see the state diagram in the report."""

    WAITING_FOR_SYSTEM = 'WAITING_FOR_SYSTEM'
    PREARM_CHECK = 'PREARM_CHECK'
    SETTING_GUIDED = 'SETTING_GUIDED'
    ARMING = 'ARMING'
    TAKING_OFF = 'TAKING_OFF'
    CLIMBING = 'CLIMBING'
    PLANNING = 'PLANNING'
    FOLLOWING = 'FOLLOWING'
    BRAKING = 'BRAKING'
    WAYPOINT_REACHED = 'WAYPOINT_REACHED'
    LANDING = 'LANDING'
    WAITING_FOR_LANDING = 'WAITING_FOR_LANDING'
    EMERGENCY_LANDING = 'EMERGENCY_LANDING'
    FINISHED = 'FINISHED'
    ERROR = 'ERROR'


AIRBORNE_STATES = {
    MissionState.CLIMBING,
    MissionState.PLANNING,
    MissionState.FOLLOWING,
    MissionState.BRAKING,
    MissionState.WAYPOINT_REACHED,
}

TERMINAL_STATES = {MissionState.FINISHED, MissionState.ERROR}
