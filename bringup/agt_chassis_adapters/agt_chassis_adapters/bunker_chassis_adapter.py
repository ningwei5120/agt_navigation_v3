"""Reference chassis adapter for the Bunker tracked base.

This node is the boundary between the unified AGT chassis contract and one
vendor driver:

  in : /agt/chassis/cmd_vel  (geometry_msgs/Twist, already guarded + smoothed)
  out: /mux/cmd_vel          (Bunker driver input)

A new chassis keeps the AGT contract unchanged and replaces ONLY this adapter
with one that speaks its own driver protocol. Feedback (battery, e-stop,
control mode) is normalized into /agt/chassis/status so the telemetry and
fleet layers never read vendor-specific topics.

The adapter also re-arms the driver watchdog: the Bunker driver expects its
input to be refreshed at ~50 Hz and stops the base when the stream stops, so
the adapter republishes at a fixed rate and forces zero after
command_timeout_sec or while the software e-stop is latched.
"""
from __future__ import annotations

import rclpy
from agt_robot_interfaces.msg import ChassisStatus
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String


class BunkerChassisAdapter(Node):
    def __init__(self) -> None:
        super().__init__('agt_bunker_chassis_adapter')
        defaults = {
            'input_topic': '/agt/chassis/cmd_vel',
            'output_topic': '/mux/cmd_vel',
            'publish_rate_hz': 50.0,
            'command_timeout_sec': 0.30,
            'control_mode_topic': '/agt/control/mode',
            'e_stop_state_topic': '/agt/e_stop/state',
            'status_topic': '/agt/chassis/status',
            'status_rate_hz': 2.0,
            'chassis_profile': 'bunker_tracked',
            'battery_percent': -1.0,
            'battery_voltage': -1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._target = Twist()
        self._last_rx_ns = 0
        self._estop = False
        self._control_mode = 'navigation'

        latched_qos = QoSProfile(depth=1)
        latched_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.pub = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 20)
        self.status_pub = self.create_publisher(
            ChassisStatus, self.get_parameter('status_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self._on_cmd, 20)
        self.create_subscription(
            String, self.get_parameter('control_mode_topic').value,
            self._on_control_mode, latched_qos)
        self.create_subscription(
            Bool, self.get_parameter('e_stop_state_topic').value,
            self._on_estop, latched_qos)

        rate = max(float(self.get_parameter('publish_rate_hz').value), 1.0)
        self.create_timer(1.0 / rate, self._tick)
        status_rate = max(float(self.get_parameter('status_rate_hz').value), 0.2)
        self.create_timer(1.0 / status_rate, self._publish_status)
        self.get_logger().info(
            f'chassis adapter ({self.get_parameter("chassis_profile").value}): '
            f'{self.get_parameter("input_topic").value} -> '
            f'{self.get_parameter("output_topic").value} @ {rate:.1f} Hz')

    def _on_cmd(self, msg: Twist) -> None:
        if self._estop:
            self._target = Twist()
            self._last_rx_ns = 0
            return
        self._target = msg
        self._last_rx_ns = self.get_clock().now().nanoseconds

    def _on_control_mode(self, msg: String) -> None:
        mode = str(msg.data).strip().lower()
        if mode in ('navigation', 'manual'):
            self._control_mode = mode

    def _on_estop(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if self._estop:
            self._target = Twist()
            self._last_rx_ns = 0

    def _tick(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        timeout = float(self.get_parameter('command_timeout_sec').value)
        fresh = (
            self._last_rx_ns > 0
            and (now_ns - self._last_rx_ns) / 1e9 <= timeout
        )
        if fresh and not self._estop:
            self.pub.publish(self._target)
        else:
            self.pub.publish(Twist())

    def _publish_status(self) -> None:
        msg = ChassisStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.chassis_profile = str(self.get_parameter('chassis_profile').value)
        msg.battery_percent = float(self.get_parameter('battery_percent').value)
        msg.battery_voltage = float(self.get_parameter('battery_voltage').value)
        msg.e_stop = self._estop
        msg.control_mode = self._control_mode
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BunkerChassisAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
