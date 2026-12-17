"""ArduPilot DDS adapter implementing VehicleInterface."""

from __future__ import annotations

import math
from typing import Callable, Optional

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors
from ardupilot_msgs.srv import ModeSwitch
from ardupilot_msgs.srv import Takeoff
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from ..mission.interfaces import ResultCallback
from ..mission.interfaces import VehicleInterface
from ..mission.interfaces import VehicleStatus


class ArduPilotInterface(VehicleInterface):
    """Services, status and velocity topic of ArduPilot (GUIDED mode).

    The DDS namespace (/ap or /ap/v1) is bound after it is detected.
    """

    def __init__(
        self,
        node: Node,
        cmd_vel_frame: str = 'map',
        on_status: Optional[Callable[[VehicleStatus], None]] = None,
        on_pose: Optional[Callable[[PoseStamped], None]] = None,
        on_twist: Optional[Callable[[TwistStamped], None]] = None,
    ) -> None:
        """Store callbacks; ROS entities are created in bind()."""
        self.node = node
        self.cmd_vel_frame = cmd_vel_frame
        self.on_status = on_status
        self.on_pose = on_pose
        self.on_twist = on_twist
        self.prefix: Optional[str] = None
        self._clients = {}
        self._velocity_pub = None

    @property
    def bound(self) -> bool:
        """True after the namespace was bound."""
        return self.prefix is not None

    def bind(self, prefix: str) -> None:
        """Create clients, publishers and subscriptions under the prefix."""
        if self.bound:
            return
        self.prefix = prefix
        node = self.node
        self._clients = {
            'prearm': node.create_client(Trigger, f'{prefix}/prearm_check'),
            'mode': node.create_client(ModeSwitch, f'{prefix}/mode_switch'),
            'arm': node.create_client(ArmMotors, f'{prefix}/arm_motors'),
            'takeoff': node.create_client(
                Takeoff, f'{prefix}/experimental/takeoff'),
        }
        self._velocity_pub = node.create_publisher(
            TwistStamped, f'{prefix}/cmd_vel', 10)
        node.create_subscription(Status, f'{prefix}/status',
                                 self._status_callback, qos_profile_sensor_data)
        if self.on_pose is not None:
            node.create_subscription(PoseStamped, f'{prefix}/pose/filtered',
                                     self.on_pose, qos_profile_sensor_data)
        if self.on_twist is not None:
            node.create_subscription(TwistStamped, f'{prefix}/twist/filtered',
                                     self.on_twist, qos_profile_sensor_data)
        node.get_logger().info(f'ArduPilot DDS namespace: {prefix}')

    def _status_callback(self, msg: Status) -> None:
        if self.on_status is not None:
            self.on_status(VehicleStatus(bool(msg.armed), bool(msg.flying),
                                         int(msg.mode)))

    def services_ready(self) -> bool:
        """All four services are available."""
        return self.bound and all(
            client.service_is_ready() for client in self._clients.values())

    def _call(self, name: str, request, parse, callback: ResultCallback) -> None:
        future = self._clients[name].call_async(request)

        def done(fut) -> None:
            try:
                response = fut.result()
            except Exception as error:  # noqa: BLE001 - report any failure
                callback(False, f'{name} service failed: {error}')
                return
            ok, message = parse(response)
            callback(ok, message)

        future.add_done_callback(done)

    def prearm_check(self, callback: ResultCallback) -> None:
        """std_srvs/Trigger pre-arm check."""
        self._call('prearm', Trigger.Request(),
                   lambda r: (bool(r.success), r.message), callback)

    def set_mode(self, mode: int, callback: ResultCallback) -> None:
        """Mode switch; success only if the reported mode matches."""
        request = ModeSwitch.Request()
        request.mode = int(mode)
        self._call(
            'mode', request,
            lambda r: (bool(r.status) and int(r.curr_mode) == int(mode),
                       f'current mode {r.curr_mode}'),
            callback)

    def arm(self, callback: ResultCallback) -> None:
        """Arm the motors."""
        request = ArmMotors.Request()
        request.arm = True
        self._call('arm', request, lambda r: (bool(r.result), ''), callback)

    def takeoff(self, altitude: float, callback: ResultCallback) -> None:
        """GUIDED takeoff to the altitude."""
        request = Takeoff.Request()
        request.alt = float(altitude)
        self._call('takeoff', request, lambda r: (bool(r.status), ''), callback)

    def send_velocity(self, vx: float, vy: float) -> None:
        """Publish a horizontal velocity, vertical velocity zero."""
        if self._velocity_pub is None:
            return
        if not (math.isfinite(vx) and math.isfinite(vy)):
            vx = vy = 0.0
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.cmd_vel_frame
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        self._velocity_pub.publish(msg)
