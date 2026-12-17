"""ROS 2 mission node: mission manager, planner and path follower.

The node only adapts ROS topics, services and TF to MissionContext; all
decisions are made by MissionStateMachine and its state handlers.
"""

from __future__ import annotations

import json
import math
import time

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path
import rclpy
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

from .ardupilot_interface import ArduPilotInterface
from .conversions import grid_from_msg
from .conversions import path_to_msg
from .conversions import scan_from_msg
from ..core.geometry import yaw_from_quaternion
from ..core.mission_logger import MissionLogger
from ..mission.ap_namespace import detect_ap_prefix
from ..mission.config import MissionConfig
from ..mission.context import MissionContext
from ..mission.interfaces import MissionOutput
from ..mission.interfaces import Pose
from ..mission.state_machine import MissionStateMachine

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class RosMissionOutput(MissionOutput):
    """Publishes paths/status and forwards log messages to rclpy."""

    def __init__(self, node: Node, frame_id: str) -> None:
        """Create publishers."""
        self.node = node
        self.frame_id = frame_id
        self.path_pub = node.create_publisher(Path, '/planned_path', LATCHED)
        self.status_pub = node.create_publisher(String, '/mission/status', 10)

    def publish_path(self, points):
        """Publish nav_msgs/Path in the map frame."""
        self.path_pub.publish(path_to_msg(
            points, self.frame_id, self.node.get_clock().now().to_msg()))

    def publish_status(self, status):
        """Publish the status as JSON."""
        self.status_pub.publish(String(data=json.dumps(status)))

    def info(self, message):
        """Info log."""
        self.node.get_logger().info(message)

    def warn(self, message):
        """Warning log."""
        self.node.get_logger().warning(message)

    def error(self, message):
        """Error log."""
        self.node.get_logger().error(message)


class MissionNode(Node):
    """Builds the mission context and runs the state machine on a timer."""

    def __init__(self) -> None:
        """Declare parameters, create interfaces and the timer."""
        super().__init__('mission_node')
        for name, default in MissionConfig.defaults().items():
            self.declare_parameter(name, default)
        self.declare_parameter('cmd_vel_frame', 'map')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_topic', '/map')

        self.config = MissionConfig.from_getter(
            lambda name: self.get_parameter(name).value)
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.mission_logger = MissionLogger(self.config.log_dir,
                                            self.config.run_name)
        self.mission_logger.write_json('config.json', {
            name: self.get_parameter(name).value
            for name in MissionConfig.defaults()})

        self.vehicle = ArduPilotInterface(
            self, self.get_parameter('cmd_vel_frame').value,
            on_status=self._on_status, on_pose=self._on_ap_pose,
            on_twist=self._on_twist)
        self.ctx = MissionContext(
            self.config, self.vehicle,
            RosMissionOutput(self, self.map_frame),
            self._now, self.mission_logger)
        self.machine = MissionStateMachine(self.ctx)
        self._altitude = None
        self._clock_started = False
        self._last_wait_report = 0.0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self._on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value,
                                 self._on_map, LATCHED)
        self.create_subscription(Bool, '/obstacles/static_ready',
                                 self._on_obstacles_ready, LATCHED)
        self.create_subscription(String, '/obstacles/events',
                                 self._on_obstacle_event, LATCHED)
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/markers', LATCHED)
        self.trajectory_pub = self.create_publisher(Path, '/mission/trajectory', 10)
        self.trajectory: list = []
        self.markers_published = False
        # Timers run on the steady (wall) clock: with use_sim_time a ROS timer
        # would never fire before /clock arrives, hiding what is missing.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0, self._publish_visuals, clock=steady)
        self.timer = self.create_timer(self.config.control_period,
                                       self._control_loop, clock=steady)
        self.get_logger().info(
            f'Mission node started, log directory: {self.mission_logger.directory}')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_status(self, status) -> None:
        self.ctx.on_status(status)

    def _on_ap_pose(self, msg: PoseStamped) -> None:
        self._altitude = msg.pose.position.z

    def _on_twist(self, msg: TwistStamped) -> None:
        self.ctx.on_velocity(msg.twist.linear.x, msg.twist.linear.y)

    def _on_scan(self, msg: LaserScan) -> None:
        self.ctx.on_scan(scan_from_msg(msg))

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.ctx.on_map(grid_from_msg(msg))

    def _on_obstacles_ready(self, msg: Bool) -> None:
        if msg.data and not self.ctx.obstacles_ready:
            self.ctx.obstacles_ready = True
            self.ctx.event('STATIC_OBSTACLES_READY')

    def _on_obstacle_event(self, msg: String) -> None:
        data = json.loads(msg.data)
        name = data.pop('event', 'OBSTACLE')
        self.ctx.event(name, **data)
        self.get_logger().info(f'Obstacle event {name}: {data}')

    def _update_pose(self) -> None:
        """Pose in the map frame from TF (SLAM map -> base_link)."""
        if self._altitude is None:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except TransformException:
            return
        stamp = Time.from_msg(transform.header.stamp).nanoseconds / 1e9
        if self._now() - stamp > self.config.pose_timeout:
            return
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        if all(math.isfinite(v) for v in (t.x, t.y, yaw)):
            self.ctx.on_pose(Pose(t.x, t.y, self._altitude, yaw))

    def _control_loop(self) -> None:
        if self._now() <= 0.0:
            self._report_wait('simulation clock /clock')
            return
        if not self._clock_started:
            self._clock_started = True
            self.ctx.runtime.state_since = self._now()
        if not self.vehicle.bound:
            prefix = detect_ap_prefix(
                name for name, _ in self.get_topic_names_and_types())
            if prefix is None:
                self._report_wait('ArduPilot DDS topics (/ap/...)')
                return
            self.vehicle.bind(prefix)
        self._update_pose()
        self.machine.step()

    def _report_wait(self, what: str) -> None:
        """Log what the node waits for, at most every 5 s of wall time."""
        now = time.monotonic()
        if now - self._last_wait_report >= 5.0:
            self._last_wait_report = now
            self.get_logger().info(f'Waiting for {what}')

    def _publish_visuals(self) -> None:
        """Waypoint markers (once) and the flown trajectory for RViz."""
        targets = self.ctx.route.targets
        if targets and not self.markers_published:
            self.markers_pub.publish(self._waypoint_markers(targets))
            self.markers_published = True
        if self.ctx.pose is not None:
            point = self.ctx.position
            if not self.trajectory or (abs(point.x - self.trajectory[-1].x)
                                       + abs(point.y - self.trajectory[-1].y)) > 0.05:
                self.trajectory.append(point)
            self.trajectory_pub.publish(path_to_msg(
                self.trajectory, self.map_frame, self.get_clock().now().to_msg()))

    def _waypoint_markers(self, targets) -> MarkerArray:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for index, target in enumerate(targets):
            for kind in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                marker = Marker()
                marker.header.frame_id = self.map_frame
                marker.header.stamp = stamp
                marker.ns = 'waypoints'
                marker.id = index * 2 + (kind == Marker.TEXT_VIEW_FACING)
                marker.type = kind
                marker.pose.position.x = target.x
                marker.pose.position.y = target.y
                marker.pose.orientation.w = 1.0
                if kind == Marker.CYLINDER:
                    diameter = 2 * self.config.waypoint_tolerance
                    marker.scale.x = marker.scale.y = diameter
                    marker.scale.z = 0.05
                    marker.color.r, marker.color.g, marker.color.b = 1.0, 0.2, 0.8
                else:
                    marker.pose.position.z = 0.5
                    marker.scale.z = 0.4
                    marker.text = f'P{index + 1}'
                    marker.color.r = marker.color.g = marker.color.b = 1.0
                marker.color.a = 1.0
                markers.markers.append(marker)
        return markers

    @property
    def finished(self) -> bool:
        """True when the mission reached a terminal state."""
        return self.machine.finished and self.machine.summary_written


def main(args=None) -> None:
    """Spin until the mission finishes, then shut down (NFR-4)."""
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - errors after an external shutdown
        if rclpy.ok():
            raise
    finally:
        node.timer.cancel()
        node.machine.finalize()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
