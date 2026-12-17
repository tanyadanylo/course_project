"""Whole-mission tests: the real state machine in the kinematic simulator.

These cover scenarios T2-T5 and the error handling of section 8.5 without
Gazebo (NFR-11).
"""

import math

import pytest

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.safety import ScanData
from drone_navigation.mission.config import MissionConfig
from drone_navigation.mission.context import MissionContext
from drone_navigation.mission.interfaces import NullOutput
from drone_navigation.mission.interfaces import Pose
from drone_navigation.mission.interfaces import VehicleStatus
from drone_navigation.mission.state import MissionState
from drone_navigation.mission.state_machine import MissionStateMachine
from offline_sim import run_mission
from offline_sim import SimVehicle


def config(**kwargs):
    return MissionConfig(log_dir='/tmp/dn_tests', **kwargs)


def assert_success(result):
    metrics = result.ctx.metrics
    assert result.ctx.state is MissionState.FINISHED
    assert metrics.success, metrics.summary()
    assert len(metrics.waypoint_errors) == 5
    assert max(metrics.waypoint_errors) <= 0.2
    assert metrics.duration is not None
    assert result.vehicle.status.armed is False


def test_t2_baseline_route():
    result = run_mission(config())
    assert_success(result)
    metrics = result.ctx.metrics
    assert metrics.planned_length > 40
    assert metrics.min_clearance > 0.3


def test_t3_static_obstacle_avoided():
    result = run_mission(config(), static_obstacles=[(-2.6, 6.2)])
    assert_success(result)
    xs = [(x, y) for _, x, y, _, _ in result.trajectory]
    assert min(math.hypot(x + 2.6, y - 6.2) for x, y in xs) > 0.6


def test_t4_dynamic_obstacle_triggers_replan():
    result = run_mission(config(), dynamic=True, dynamic_waypoint=3, seed=5)
    assert_success(result)
    assert result.dynamic_obstacle is not None
    obstacle = result.dynamic_obstacle
    after = [(x, y) for t, x, y, _, _ in result.trajectory
             if t >= result.dynamic_time]
    assert after
    assert min(math.hypot(x - obstacle.x, y - obstacle.y) for x, y in after) > 0.5
    assert result.ctx.metrics.replans >= 1


@pytest.mark.parametrize('mode', ['off', 'one_iteration', 'until_stable'])
def test_t5_smoothing_modes_complete(mode):
    result = run_mission(config(smoothing_mode=mode))
    assert_success(result)


def test_check_only_does_not_arm():
    result = run_mission(config(check_only=True), max_time=10)
    assert result.ctx.state is MissionState.FINISHED
    assert result.vehicle.status.armed is False


def test_arming_rejected_is_error():
    def reject(vehicle, t):
        vehicle.reject.add('arm')
    result = run_mission(config(), vehicle_hook=reject, max_time=20)
    assert result.ctx.state is MissionState.ERROR


def test_guided_rejected_is_error():
    def reject(vehicle, t):
        vehicle.reject.add('mode')
    result = run_mission(config(), vehicle_hook=reject, max_time=20)
    assert result.ctx.state is MissionState.ERROR


def test_unexpected_disarm_in_flight():
    def disarm(vehicle, t):
        if t > 25:
            vehicle.status.armed = False
    result = run_mission(config(), vehicle_hook=disarm, max_time=60)
    assert result.ctx.state is MissionState.ERROR
    assert result.ctx.metrics.result == 'disarmed'


def test_unreachable_waypoint_lands_safely():
    result = run_mission(config(route_dx=[5.2, 7.8, 8.2, 5.8, 4.0],
                                replan_timeout=3.0))
    assert result.ctx.state is MissionState.FINISHED
    assert not result.ctx.metrics.success
    assert result.ctx.metrics.result == 'aborted: no path'
    assert len(result.ctx.metrics.waypoint_errors) == 4


def test_mission_timeout_lands():
    result = run_mission(config(mission_timeout=30.0))
    assert result.ctx.metrics.result == 'aborted: mission timeout'
    assert not result.ctx.metrics.success
    assert result.vehicle.status.flying is False


class _Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def _ready_context(**kwargs):
    clock = _Clock()
    vehicle = SimVehicle()
    ctx = MissionContext(config(**kwargs), vehicle, NullOutput(), clock)
    return ctx, vehicle, clock


def test_system_timeout_without_data():
    ctx, _, clock = _ready_context(system_timeout=5.0)
    machine = MissionStateMachine(ctx)
    for _ in range(70):
        clock.t += 0.1
        machine.step()
    assert ctx.state is MissionState.ERROR
    assert any('Waiting for' in m for m in ctx.output.messages)


def test_lost_pose_in_flight_triggers_emergency_landing():
    ctx, vehicle, clock = _ready_context()
    machine = MissionStateMachine(ctx)
    ctx.route.anchor(Point2D(0, 0))
    ctx.runtime.mission_started = 0.0
    ctx.on_status(VehicleStatus(True, True, 4))
    ctx.on_scan(ScanData([5.0] * 8, -math.pi, math.pi / 4, 0.1, 10))
    ctx.on_pose(Pose(0, 0, 2, 0))
    ctx.transition(MissionState.FOLLOWING)
    clock.t = 5.0
    ctx.on_status(VehicleStatus(True, True, 4))
    ctx.on_scan(ScanData([5.0] * 8, -math.pi, math.pi / 4, 0.1, 10))
    machine.step()
    assert ctx.state in (MissionState.EMERGENCY_LANDING,
                         MissionState.WAITING_FOR_LANDING)
    assert ctx.runtime.abort_reason.startswith('lost data')


def test_braking_critical_distance_emergency():
    ctx, vehicle, clock = _ready_context()
    handlers = MissionStateMachine(ctx).handlers
    ctx.on_scan(ScanData([0.2] * 8, -math.pi, math.pi / 4, 0.1, 10))
    ctx.on_pose(Pose(0, 0, 2, 0))
    ctx.transition(MissionState.BRAKING)
    handlers[MissionState.BRAKING].handle(ctx)
    assert ctx.state is MissionState.EMERGENCY_LANDING


def test_lidar_stop_before_obstacle():
    ctx, vehicle, clock = _ready_context()
    handlers = MissionStateMachine(ctx).handlers
    ctx.route.anchor(Point2D(10, 0))
    ranges = [5.0] * 8
    ranges[4] = 0.3  # obstacle straight ahead (angle 0)
    ctx.on_scan(ScanData(ranges, -math.pi, math.pi / 4, 0.1, 10))
    ctx.on_pose(Pose(0, 0, 2, 0))
    ctx.runtime.path = [Point2D(0, 0), Point2D(3, 0)]
    ctx.follower.set_path(ctx.runtime.path)
    ctx.transition(MissionState.FOLLOWING)
    handlers[MissionState.FOLLOWING].handle(ctx)
    assert ctx.state is MissionState.BRAKING
    assert vehicle.cmd == (0.0, 0.0)
    assert ctx.runtime.replan_pending


def test_landing_rejected_three_times_is_error():
    ctx, vehicle, clock = _ready_context()
    handlers = MissionStateMachine(ctx).handlers
    vehicle.reject.add('mode')
    ctx.on_pose(Pose(0, 0, 2, 0))
    ctx.transition(MissionState.LANDING)
    for _ in range(4):
        handlers[MissionState.LANDING].handle(ctx)
    assert ctx.state is MissionState.ERROR


def test_prearm_retry_until_ok():
    ctx, vehicle, clock = _ready_context()
    handler = MissionStateMachine(ctx).handlers[MissionState.PREARM_CHECK]
    vehicle.reject.add('prearm')
    ctx.transition(MissionState.PREARM_CHECK)
    handler.handle(ctx)
    assert ctx.state is MissionState.PREARM_CHECK
    vehicle.reject.clear()
    clock.t += 1.0
    handler.handle(ctx)
    assert ctx.state is MissionState.PREARM_CHECK
    clock.t += 1.5
    handler.handle(ctx)
    assert ctx.state is MissionState.SETTING_GUIDED


def test_wall_behind_control_point_does_not_stop_approach():
    ctx, vehicle, clock = _ready_context()
    handlers = MissionStateMachine(ctx).handlers
    ctx.route.anchor(Point2D(10, 0))
    ranges = [5.0] * 8
    ranges[4] = 0.4  # wall ahead, but behind the end of the path (0.3 m)
    ctx.on_scan(ScanData(ranges, -math.pi, math.pi / 4, 0.1, 10))
    ctx.on_pose(Pose(0, 0, 2, 0))
    ctx.on_map(GridMap.empty(40, 40, 0.1, -2.0, -2.0))
    ctx.runtime.path = [Point2D(0, 0), Point2D(0.3, 0)]
    ctx.follower.set_path(ctx.runtime.path)
    ctx.transition(MissionState.FOLLOWING)
    handlers[MissionState.FOLLOWING].handle(ctx)
    assert ctx.state is MissionState.FOLLOWING
    assert vehicle.cmd[0] > 0


def test_localization_jump_brakes_and_replans():
    """A single pose glitch (SLAM correction) stops the drone and replans."""
    state = {'done': False}

    def glitch(vehicle, t):
        if not state['done'] and t >= 40.0:
            state['done'] = True
            vehicle.x += 1.0
        elif state['done'] and state.get('restore') is None:
            state['restore'] = True
            vehicle.x -= 1.0

    result = run_mission(config(), vehicle_hook=glitch)
    assert result.ctx.localization_jumps >= 1
    assert result.ctx.metrics.success
