"""Publish chassis static frames from a single layout YAML file.

The navigation stack no longer embeds a fixed URDF for sensor placement: a new
chassis layout only needs a new layout YAML describing `base_link` and the
sensor mount transforms. This file is the stack's single source of truth for
sensor placement; consumers that must agree with the physical robot
(Batch-LIO body->base_link derivation, relocalization mount conversion,
obstacle-cloud transforms) all resolve through this static TF chain at runtime.

Layout schema (all transforms are parent -> child):

  layout_id: <string>
  frames:
    - parent: base_link
      child: livox_frame
      xyz: [x, y, z]          # meters
      rpy_deg: [roll, pitch, yaw]  # degrees
"""
from __future__ import annotations

import math
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


def rpy_to_quaternion(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class ChassisTfPublisher(Node):
    def __init__(self) -> None:
        super().__init__('agt_chassis_tf_publisher')
        self.declare_parameter('layout_file', '')
        layout_file = str(self.get_parameter('layout_file').value).strip()
        if not layout_file:
            raise RuntimeError('layout_file parameter is required')

        path = Path(layout_file).expanduser()
        data = yaml.safe_load(path.read_text(encoding='utf-8')) or {}
        frames = data.get('frames') or []
        if not frames:
            raise RuntimeError(f'chassis layout {path} contains no frames')

        transforms = []
        for entry in frames:
            parent = str(entry.get('parent', '')).strip()
            child = str(entry.get('child', '')).strip()
            if not parent or not child:
                raise RuntimeError(f'invalid chassis frame entry in {path}: {entry!r}')
            xyz = [float(v) for v in (entry.get('xyz') or [0.0, 0.0, 0.0])]
            rpy_deg = [float(v) for v in (entry.get('rpy_deg') or [0.0, 0.0, 0.0])]
            if len(xyz) != 3 or len(rpy_deg) != 3:
                raise RuntimeError(
                    f'xyz/rpy_deg must contain exactly three values: {entry!r}')

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.x = xyz[0]
            t.transform.translation.y = xyz[1]
            t.transform.translation.z = xyz[2]
            qx, qy, qz, qw = rpy_to_quaternion(
                math.radians(rpy_deg[0]),
                math.radians(rpy_deg[1]),
                math.radians(rpy_deg[2]),
            )
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            transforms.append(t)

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(transforms)
        chain = ', '.join(
            f'{t.header.frame_id}->{t.child_frame_id}' for t in transforms)
        self.get_logger().info(
            f'chassis layout {data.get("layout_id", path.stem)}: '
            f'{len(transforms)} static frames ({chain})')


def main(args=None):
    rclpy.init(args=args)
    node = ChassisTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
