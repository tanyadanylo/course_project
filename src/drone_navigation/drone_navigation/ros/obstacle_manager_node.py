"""Test obstacles: static (before takeoff) and dynamic (during the flight).

Static obstacles are validated against the real walls of the world, the
control points and the start position, and must lie on the route planned
in the obstacle-free world. The dynamic obstacle is created once, at a
random point of the currently published path ahead of the drone.
"""

from __future__ import annotations

import json
import math
import random

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path
import rclpy
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import String

from .conversions import grid_from_msg
from .conversions import points_from_path
from ..core.gazebo_spawner import GazeboSpawner
from ..core.geometry import absolute_targets
from ..core.geometry import distance_to_segment
from ..core.geometry import Point2D
from ..core.obstacle_placement import ObstaclePlacer
from ..core.obstacle_placement import PlacementRules
from ..core.planning.factory import create_planner
from ..core.planning.path_service import PathService
from ..core.planning.path_service import PlanningSettings
from ..core.world_walls import load_walls
from ..core.world_walls import rasterize
from ..core.world_walls import Rect

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def shift_walls(walls, dx: float, dy: float) -> list[Rect]:
    """World walls expressed in the map frame (map = world - offset)."""
    return [Rect(w.name, w.x_min - dx, w.x_max - dx, w.y_min - dy, w.y_max - dy)
            for w in walls]


class ObstacleManagerNode(Node):
    """Creates obstacles for scenarios T3 and T4."""

    def __init__(self) -> None:
        """Declare parameters, spawn static obstacles, arm the dynamic one."""
        super().__init__('obstacle_manager')
        share = get_package_share_directory('drone_navigation')
        params = {
            'world_name': 'maze',
            'world_file': f'{share}/worlds/iris_maze_lab2.sdf',
            'world_offset_x': 0.0,
            'world_offset_y': 0.0,
            'obstacle_size': 0.6,
            'obstacle_height': 3.0,
            'static_x': [0.0],
            'static_y': [0.0],
            'static_enabled': False,
            'dynamic_enabled': False,
            'dynamic_waypoint': 1,
            'dynamic_delay_min': 2.0,
            'dynamic_delay_max': 5.0,
            'dynamic_x': float('nan'),
            'dynamic_y': float('nan'),
            'seed': -1,
            'route_dx': [5.2, 7.8, 8.2, 5.8, 4.7],
            'route_dy': [0.2, -0.1, 0.8, 1.4, 0.5],
            'safety_margin': 0.5,
            'algorithm': 'B',
            'smoothing_mode': 'until_stable',
        }
        for name, default in params.items():
            self.declare_parameter(name, default)
        get = lambda name: self.get_parameter(name).value  # noqa: E731

        self.offset = (float(get('world_offset_x')), float(get('world_offset_y')))
        self.size = float(get('obstacle_size'))
        self.height = float(get('obstacle_height'))
        self.walls = shift_walls(load_walls(get('world_file')), *self.offset)
        self.targets = absolute_targets(
            (0.0, 0.0), zip(get('route_dx'), get('route_dy')))
        self.service = PathService(
            create_planner(get('algorithm')),
            PlanningSettings(safety_margin=float(get('safety_margin'))))
        self.placer = ObstaclePlacer(self.service, PlacementRules(size=self.size),
                                     self.walls)
        self.spawner = GazeboSpawner(get('world_name'))
        seed = int(get('seed'))
        self.rng = random.Random(None if seed < 0 else seed)

        self.ready_pub = self.create_publisher(Bool, '/obstacles/static_ready', LATCHED)
        self.events_pub = self.create_publisher(String, '/obstacles/events', LATCHED)
        self.status = {}
        self.path: list[Point2D] = []
        self.grid = None
        self.dynamic_enabled = bool(get('dynamic_enabled'))
        self.dynamic_waypoint = int(get('dynamic_waypoint'))
        self.manual = (float(get('dynamic_x')), float(get('dynamic_y')))
        self.delay = self.rng.uniform(float(get('dynamic_delay_min')),
                                      float(get('dynamic_delay_max')))
        self.armed_at = None
        self.dynamic_done = False

        if bool(get('static_enabled')):
            self._spawn_static(list(zip(get('static_x'), get('static_y'))))
        self.ready_pub.publish(Bool(data=True))

        if self.dynamic_enabled:
            self.create_subscription(String, '/mission/status', self._on_status, 10)
            self.create_subscription(Path, '/planned_path', self._on_path, LATCHED)
            self.create_subscription(OccupancyGrid, '/map', self._on_map, LATCHED)
            self.timer = self.create_timer(
                0.2, self._dynamic_step, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info(
                f'Dynamic obstacle armed for leg to waypoint '
                f'{self.dynamic_waypoint}, delay {self.delay:.1f} s')

    def _truth_grid(self):
        return rasterize(self.walls, 0.05,
                         (-12.0 - self.offset[0], 12.0 - self.offset[0],
                          -12.0 - self.offset[1], 12.0 - self.offset[1]))

    def _spawn_static(self, centers) -> None:
        truth = self._truth_grid()
        for index, (x, y) in enumerate(centers):
            center = Point2D(float(x), float(y))
            problems = self.placer.validate_static(
                center, truth, Point2D(0.0, 0.0), self.targets)
            if problems:
                self._event('STATIC_REJECTED', x=center.x, y=center.y,
                            problems=problems)
                self.get_logger().error(
                    f'Static obstacle ({center.x}, {center.y}) rejected: {problems}')
                continue
            self._spawn(f'static_obstacle_{index}', center, 'STATIC')

    def _on_status(self, msg: String) -> None:
        self.status = json.loads(msg.data)

    def _on_path(self, msg: Path) -> None:
        self.path = points_from_path(msg)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.grid = grid_from_msg(msg)

    def _dynamic_step(self) -> None:
        if self.dynamic_done or self.status.get('state') != 'FOLLOWING' \
                or 'x' not in self.status:
            return
        if self.status.get('waypoint') != self.dynamic_waypoint - 1:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.armed_at is None:
            self.armed_at = now
            return
        if now - self.armed_at < self.delay or self.grid is None or not self.path:
            return
        drone = Point2D(self.status['x'], self.status['y'])
        goal = self.targets[self.dynamic_waypoint - 1]
        grid = self.service.build_grid(self.grid, (), [drone, goal])
        if math.isfinite(self.manual[0]) and math.isfinite(self.manual[1]):
            center = Point2D(*self.manual)
            problems = self.placer.violations(center, grid, drone, self.targets, goal)
            if problems:
                self._event('DYNAMIC_REJECTED', x=center.x, y=center.y,
                            problems=problems)
                self.dynamic_done = True
                return
        else:
            remaining = self._remaining_path(drone)
            center = self.placer.choose_on_path(remaining, grid, drone,
                                                self.targets, goal, self.rng)
            if center is None:
                return
        self.dynamic_done = True
        self._spawn('dynamic_obstacle', center, 'DYNAMIC',
                    drone=[round(drone.x, 3), round(drone.y, 3)])

    def _remaining_path(self, drone: Point2D) -> list[Point2D]:
        best = min(range(len(self.path) - 1), default=0, key=lambda i:
                   distance_to_segment(drone, self.path[i], self.path[i + 1]))
        return [drone] + self.path[best + 1:]

    def _spawn(self, name: str, center: Point2D, kind: str, **details) -> None:
        world_x = center.x + self.offset[0]
        world_y = center.y + self.offset[1]
        ok = self.spawner.spawn_box(name, world_x, world_y, self.size, self.height)
        self._event(f'{kind}_SPAWNED' if ok else f'{kind}_SPAWN_FAILED',
                    x=round(center.x, 3), y=round(center.y, 3),
                    world_x=round(world_x, 3), world_y=round(world_y, 3),
                    size=self.size, **details)
        log = self.get_logger().info if ok else self.get_logger().error
        log(f"{kind} obstacle {'created' if ok else 'NOT created'} at map "
            f'({center.x:.2f}, {center.y:.2f})')

    def _event(self, name: str, **details) -> None:
        self.events_pub.publish(String(data=json.dumps({'event': name, **details})))


def main(args=None) -> None:
    """Spin until interrupted."""
    rclpy.init(args=args)
    node = ObstacleManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - errors after an external shutdown
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
