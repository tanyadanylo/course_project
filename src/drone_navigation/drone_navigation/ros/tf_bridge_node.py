"""TF for SLAM: odom -> base_link from ArduPilot pose, base_link -> LiDAR.

ArduPilot publishes its filtered ENU pose relative to the EKF origin (the
start position), which is used as the odometry frame of SLAM Toolbox.
"""

from __future__ import annotations

import math

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster
from tf2_ros import TransformBroadcaster

from ..mission.ap_namespace import detect_ap_prefix


class TfBridgeNode(Node):
    """Republishes the ArduPilot pose as TF."""

    def __init__(self) -> None:
        """Declare parameters and publish the static LiDAR transform."""
        super().__init__('tf_bridge_node')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        # 'auto': take the frame from the first LaserScan header.
        self.declare_parameter('lidar_frame', 'auto')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('lidar_height', 0.15)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.subscribed = False
        self.lidar_frame = None
        lidar_frame = self.get_parameter('lidar_frame').value
        if lidar_frame != 'auto':
            self._publish_lidar_transform(lidar_frame)
        else:
            self.scan_subscription = self.create_subscription(
                LaserScan, self.get_parameter('scan_topic').value,
                self._on_scan, qos_profile_sensor_data)
        self.timer = self.create_timer(
            0.5, self._bind, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_scan(self, msg: LaserScan) -> None:
        if self.lidar_frame is None and msg.header.frame_id:
            self._publish_lidar_transform(msg.header.frame_id)

    def _publish_lidar_transform(self, frame: str) -> None:
        self.lidar_frame = frame
        self.get_logger().info(f'Static TF {self.base_frame} -> {frame}')
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.base_frame
        transform.child_frame_id = frame
        transform.transform.translation.z = float(
            self.get_parameter('lidar_height').value)
        transform.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(transform)

    def _bind(self) -> None:
        if self.subscribed:
            return
        prefix = detect_ap_prefix(
            name for name, _ in self.get_topic_names_and_types())
        if prefix is None:
            return
        self.create_subscription(PoseStamped, f'{prefix}/pose/filtered',
                                 self._on_pose, qos_profile_sensor_data)
        self.subscribed = True
        self.timer.cancel()
        self.get_logger().info(f'Publishing {self.odom_frame} -> '
                               f'{self.base_frame} from {prefix}/pose/filtered')

    def _on_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        norm = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if not math.isfinite(norm) or norm < 1e-9 or not all(
                math.isfinite(v) for v in (p.x, p.y, p.z)):
            return
        stamp = self.get_clock().now()
        if stamp.nanoseconds == 0:
            return
        transform = TransformStamped()
        transform.header.stamp = stamp.to_msg()
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation.x = q.x / norm
        transform.transform.rotation.y = q.y / norm
        transform.transform.rotation.z = q.z / norm
        transform.transform.rotation.w = q.w / norm
        self.broadcaster.sendTransform(transform)


def main(args=None) -> None:
    """Spin until interrupted."""
    rclpy.init(args=args)
    node = TfBridgeNode()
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
