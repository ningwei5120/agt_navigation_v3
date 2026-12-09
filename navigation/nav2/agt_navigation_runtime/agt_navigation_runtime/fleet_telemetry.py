"""Aggregated per-robot telemetry for the fleet platform.

Publishes agt_robot_interfaces/FleetTelemetry on /agt/fleet/telemetry at a
low rate (default 2 Hz) so the platform needs only ONE rosbridge
subscription per robot. The node is read-only: it never commands motion.
"""
from __future__ import annotations

import json
import math

import rclpy
from agt_robot_interfaces.msg import (
    ChassisStatus,
    FleetTelemetry,
    LocalizationStatus,
    MapStatus,
    MissionStatus,
)
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


def quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class FleetTelemetryNode(Node):
    def __init__(self) -> None:
        super().__init__('agt_fleet_telemetry')
        defaults = {
            'robot_id': '',
            'robot_name': '',
            'publish_rate_hz': 2.0,
            'global_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'local_odom_topic': '/agt/odometry/local',
            'localization_status_topic': '/agt/localization/status',
            'mission_status_topic': '/agt/mission/status',
            'map_status_topic': '/agt/map/status',
            'control_mode_topic': '/agt/control/mode',
            'e_stop_state_topic': '/agt/e_stop/state',
            'chassis_status_topic': '/agt/chassis/status',
            'extras_topics': '',
            'output_topic': '/agt/fleet/telemetry',
            'battery_percent': -1.0,
            'battery_voltage': -1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._loc = None
        self._mission = None
        self._map = None
        self._odom = None
        self._estop = False
        self._control_mode = 'navigation'
        self._chassis = None
        self._extras: dict = {}

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(FleetTelemetry, self.get_parameter('output_topic').value, 10)
        self.create_subscription(
            LocalizationStatus, self.get_parameter('localization_status_topic').value,
            self._on_localization, 20)
        self.create_subscription(
            MissionStatus, self.get_parameter('mission_status_topic').value, self._on_mission, 20)
        self.create_subscription(
            MapStatus, self.get_parameter('map_status_topic').value, self._on_map, 10)
        self.create_subscription(
            Odometry, self.get_parameter('local_odom_topic').value, self._on_odom, 20)

        latched_qos = QoSProfile(depth=5)
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            String, self.get_parameter('control_mode_topic').value, self._on_control_mode, latched_qos)
        self.create_subscription(
            Bool, self.get_parameter('e_stop_state_topic').value, self._on_estop, latched_qos)
        self.create_subscription(
            ChassisStatus, self.get_parameter('chassis_status_topic').value,
            self._on_chassis, 10)

        extras = str(self.get_parameter('extras_topics').value).strip()
        for topic in (t.strip() for t in extras.split(',') if t.strip()):
            self.create_subscription(String, topic, self._make_extras_handler(topic), 10)

        rate = max(float(self.get_parameter('publish_rate_hz').value), 0.5)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f'fleet telemetry: robot_id={self.get_parameter("robot_id").value!r} '
            f'rate={rate:.1f} Hz -> {self.get_parameter("output_topic").value}')

    def _on_localization(self, msg) -> None:
        self._loc = msg

    def _on_mission(self, msg) -> None:
        self._mission = msg

    def _on_map(self, msg) -> None:
        self._map = msg

    def _on_odom(self, msg) -> None:
        self._odom = msg

    def _on_control_mode(self, msg) -> None:
        mode = str(msg.data).strip().lower()
        if mode in ('navigation', 'manual'):
            self._control_mode = mode

    def _on_estop(self, msg) -> None:
        self._estop = bool(msg.data)

    def _on_chassis(self, msg) -> None:
        self._chassis = msg

    def _make_extras_handler(self, topic: str):
        def _handler(msg: String) -> None:
            try:
                payload = json.loads(msg.data)
            except (TypeError, ValueError, json.JSONDecodeError):
                return
            if isinstance(payload, dict):
                self._extras.update(payload)
            else:
                self._extras[topic] = payload
        return _handler

    def _pose(self):
        for parent in (self.get_parameter('global_frame').value, self.get_parameter('odom_frame').value):
            try:
                tf = self.tf_buffer.lookup_transform(
                    parent, self.get_parameter('base_frame').value, Time(),
                    timeout=Duration(seconds=0.05))
                t = tf.transform
                return (t.translation.x, t.translation.y,
                        quaternion_to_yaw(t.rotation))
            except TransformException:
                continue
        return None

    def _publish(self) -> None:
        msg = FleetTelemetry()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robot_id = str(self.get_parameter('robot_id').value)
        msg.robot_name = str(self.get_parameter('robot_name').value)
        msg.localization_state = 0
        if self._loc is not None:
            msg.localization_state = int(self._loc.state)
            msg.global_position_std_m = float(self._loc.global_position_std_m)
            msg.global_yaw_std_deg = float(self._loc.global_yaw_std_deg)
            msg.map_id = str(self._loc.map_id)
            msg.map_version = str(self._loc.map_version)
        elif self._map is not None:
            msg.map_id = str(self._map.map_id)
            msg.map_version = str(self._map.map_version)

        pose = self._pose()
        if pose is not None:
            msg.x, msg.y, msg.yaw = pose
        elif self._odom is not None:
            p = self._odom.pose.pose.position
            msg.x, msg.y = p.x, p.y
            msg.yaw = quaternion_to_yaw(self._odom.pose.pose.orientation)
        if self._odom is not None:
            t = self._odom.twist.twist
            msg.linear_speed_mps = math.hypot(t.linear.x, t.linear.y)
            msg.angular_speed_rps = abs(t.angular.z)

        msg.battery_percent = float(self.get_parameter('battery_percent').value)
        msg.battery_voltage = float(self.get_parameter('battery_voltage').value)
        msg.control_mode = self._control_mode
        msg.e_stop_latched = self._estop
        if self._chassis is not None:
            if float(self._chassis.battery_percent) >= 0.0:
                msg.battery_percent = float(self._chassis.battery_percent)
            if float(self._chassis.battery_voltage) > 0.0:
                msg.battery_voltage = float(self._chassis.battery_voltage)
            mode = str(self._chassis.control_mode).strip().lower()
            if mode in ('navigation', 'manual'):
                msg.control_mode = mode
            msg.e_stop_latched = bool(self._chassis.e_stop) or msg.e_stop_latched

        if self._mission is not None:
            msg.mission_state = int(self._mission.state)
            msg.mission_id = str(self._mission.mission_id)
            msg.point_index = int(self._mission.point_index)
            msg.point_count = int(self._mission.point_count)
            msg.error_code = int(self._mission.error_code)
        else:
            msg.mission_state = 255
        msg.extras_json = json.dumps(self._extras, ensure_ascii=False)
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetTelemetryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
