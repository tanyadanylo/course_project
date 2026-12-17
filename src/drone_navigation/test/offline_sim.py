"""Offline kinematic simulator for testing the mission without Gazebo.

* Vehicle: first-order velocity response, takeoff/landing in z.
* LiDAR: vectorised ray casting on the ground-truth grid (with obstacles).
* SLAM: map revealed along LiDAR rays (free before the hit, occupied at it).
"""

from __future__ import annotations

from dataclasses import dataclass
from dataclasses import field
import math
from pathlib import Path
import random
from typing import Callable, Optional

import numpy as np

from drone_navigation.core.geometry import Point2D
from drone_navigation.core.grid_map import FREE
from drone_navigation.core.grid_map import GridMap
from drone_navigation.core.grid_map import OCCUPIED
from drone_navigation.core.grid_map import UNKNOWN
from drone_navigation.core.obstacle_placement import box_points
from drone_navigation.core.obstacle_placement import ObstaclePlacer
from drone_navigation.core.obstacle_placement import PlacementRules
from drone_navigation.core.safety import ScanData
from drone_navigation.core.world_walls import load_walls
from drone_navigation.core.world_walls import rasterize
from drone_navigation.mission.config import MissionConfig
from drone_navigation.mission.context import MissionContext
from drone_navigation.mission.interfaces import NullOutput
from drone_navigation.mission.interfaces import Pose
from drone_navigation.mission.interfaces import VehicleInterface
from drone_navigation.mission.interfaces import VehicleStatus
from drone_navigation.mission.state import MissionState
from drone_navigation.mission.state_machine import MissionStateMachine

WORLD = Path(__file__).resolve().parents[1] / 'worlds' / 'iris_maze_lab2.sdf'


class SimVehicle(VehicleInterface):
    """Kinematic ArduPilot stand-in; services answer immediately."""

    def __init__(self, x=0.0, y=0.0, tau=0.4):
        """Drone on the ground at (x, y)."""
        self.x, self.y, self.z = x, y, 0.0
        self.vx = self.vy = 0.0
        self.cmd = (0.0, 0.0)
        self.tau = tau
        self.status = VehicleStatus(False, False, 0)
        self.target_z = 0.0
        self.landing = False
        self.reject = set()

    def services_ready(self):
        """Report the services as ready."""
        return True

    def prearm_check(self, callback):
        """Pass unless rejected."""
        callback('prearm' not in self.reject, 'sim')

    def set_mode(self, mode, callback):
        """Switch mode."""
        if 'mode' in self.reject:
            callback(False, 'rejected')
            return
        self.status.mode = mode
        if mode == self.LAND_MODE:
            self.landing = True
        callback(True, '')

    def arm(self, callback):
        """Arm."""
        ok = 'arm' not in self.reject
        self.status.armed = ok
        callback(ok, '')

    def takeoff(self, altitude, callback):
        """Climb to the altitude."""
        self.target_z = altitude
        self.status.flying = True
        callback(True, '')

    def send_velocity(self, vx, vy):
        """Store the command."""
        self.cmd = (vx, vy)

    def step(self, dt):
        """Integrate the motion."""
        if self.landing:
            self.cmd = (0.0, 0.0)
            self.z = max(0.0, self.z - 0.5 * dt)
            if self.z <= 0.0:
                self.status.flying = False
                self.status.armed = False
        elif self.status.flying:
            self.z += max(-1.0, min(1.0, (self.target_z - self.z))) * dt
        alpha = dt / (self.tau + dt)
        self.vx += (self.cmd[0] - self.vx) * alpha
        self.vy += (self.cmd[1] - self.vy) * alpha
        if self.status.flying:
            self.x += self.vx * dt
            self.y += self.vy * dt


@dataclass
class SimWorld:
    """Ground truth grid + revealed map."""

    truth: GridMap
    known: GridMap = None
    obstacles: list = field(default_factory=list)
    beams: int = 180
    max_range: float = 12.0

    def __post_init__(self):
        """Start with an unknown map."""
        self.known = self.truth.copy()
        self.known.data[:] = UNKNOWN
        self.angles = np.linspace(-math.pi, math.pi, self.beams, endpoint=False)
        steps = np.arange(0.0, self.max_range, self.truth.resolution / 2)
        self.steps = steps

    def add_box(self, center: Point2D, size: float):
        """Add an obstacle to the ground truth."""
        self.truth.mark_points(box_points(center, size, self.truth.resolution / 2))
        self.obstacles.append((center, size))

    def scan(self, x, y, yaw):
        """Cast rays; returns ScanData and updates the revealed map."""
        g = self.truth
        heading = self.angles[:, None] + yaw
        xs = x + np.cos(heading) * self.steps[None, :]
        ys = y + np.sin(heading) * self.steps[None, :]
        cols = np.floor((xs - g.origin_x) / g.resolution).astype(int)
        rows = np.floor((ys - g.origin_y) / g.resolution).astype(int)
        inside = (rows >= 0) & (rows < g.height) & (cols >= 0) & (cols < g.width)
        rows_c = np.clip(rows, 0, g.height - 1)
        cols_c = np.clip(cols, 0, g.width - 1)
        hit = inside & (g.data[rows_c, cols_c] == OCCUPIED)
        any_hit = hit.any(axis=1)
        first = np.where(any_hit, hit.argmax(axis=1), len(self.steps) - 1)
        ranges = np.where(any_hit, self.steps[first], np.inf)
        for b in range(self.beams):
            n = first[b]
            r, c = rows_c[b, :n], cols_c[b, :n]
            ok = inside[b, :n]
            self.known.data[r[ok], c[ok]] = FREE
            if any_hit[b]:
                self.known.data[rows_c[b, n], cols_c[b, n]] = OCCUPIED
        return ScanData(list(ranges), -math.pi,
                        2 * math.pi / self.beams, 0.15, self.max_range)


@dataclass
class SimResult:
    """Outcome of an offline mission."""

    ctx: MissionContext
    machine: MissionStateMachine
    vehicle: SimVehicle
    world: SimWorld
    time: float
    trajectory: list
    dynamic_obstacle: Optional[Point2D] = None
    dynamic_time: Optional[float] = None


def run_mission(
    config: Optional[MissionConfig] = None,
    static_obstacles=(),
    dynamic: bool = False,
    dynamic_waypoint: int = 0,
    seed: int = 1,
    max_time: float = 900.0,
    dt: float = 0.1,
    vehicle_hook: Optional[Callable[[SimVehicle, float], None]] = None,
    logger=None,
) -> SimResult:
    """Run the full state machine in the kinematic simulator."""
    config = config or MissionConfig(log_dir='/tmp/dn_sim')
    truth = rasterize(load_walls(str(WORLD)))
    world = SimWorld(truth)
    for center in static_obstacles:
        world.add_box(Point2D(*center), 0.6)
    vehicle = SimVehicle()
    t = [0.0]
    output = NullOutput()
    ctx = MissionContext(config, vehicle, output, lambda: t[0], logger)
    machine = MissionStateMachine(ctx)
    rng = random.Random(seed)
    placer = ObstaclePlacer(ctx.path_service, PlacementRules(),
                            load_walls(str(WORLD)))
    placed = None
    placed_at = None
    trajectory = []
    following_since = None
    scan_every = 1
    step = 0
    while t[0] < max_time and not machine.finished:
        vehicle.step(dt)
        if vehicle_hook:
            vehicle_hook(vehicle, t[0])
        ctx.on_status(VehicleStatus(vehicle.status.armed, vehicle.status.flying,
                                    vehicle.status.mode))
        ctx.on_pose(Pose(vehicle.x, vehicle.y, vehicle.z, math.pi / 2))
        ctx.on_velocity(vehicle.vx, vehicle.vy)
        if step % scan_every == 0:
            ctx.on_scan(world.scan(vehicle.x, vehicle.y, math.pi / 2))
        if step % 5 == 0:
            ctx.on_map(world.known.copy())
        if (dynamic and placed is None and ctx.state is MissionState.FOLLOWING
                and ctx.route.current_index == dynamic_waypoint):
            following_since = following_since if following_since is not None else t[0]
            if t[0] - following_since > 2.0:
                grid = ctx.planning_grid()
                placed = placer.choose_on_path(
                    ctx.runtime.path, grid, ctx.position, ctx.route.targets,
                    ctx.route.current_target, rng)
                if placed is not None:
                    world.add_box(placed, 0.6)
                    placed_at = t[0]
                    ctx.event('DYNAMIC_SPAWNED', x=placed.x, y=placed.y, size=0.6)
        machine.step()
        trajectory.append((t[0], vehicle.x, vehicle.y, vehicle.z, ctx.state.value))
        t[0] += dt
        step += 1
    return SimResult(ctx, machine, vehicle, world, t[0], trajectory, placed,
                     placed_at)
