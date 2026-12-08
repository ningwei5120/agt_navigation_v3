from __future__ import annotations

import json
import math
import os
import select
import shlex
import subprocess
import tempfile
import time
from collections import deque
from pathlib import Path

import numpy as np

import rclpy
from agt_batch_lio_adapter.extrinsics import (
    compose_transform as compose_mount_transform,
    load_batch_lio_body_to_lidar,
    transform_msg_to_tuple,
)
from agt_robot_interfaces.msg import MapStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Empty, String, Header
from tf2_ros import Buffer, TransformException, TransformListener


class ServeBackendError(RuntimeError):
    """Transport-level failure of the persistent native relocalization backend."""


class _ServeBackend:
    """Long-lived native relocalization process with a line-based JSON protocol.

    The first request pays map, Polar Context and BBS asset loading; later
    requests reuse the cached native state. The client never trusts the
    process blindly: transport failures, silent exits and timeouts raise
    ServeBackendError so the caller can fall back to the one-shot command.
    """

    def __init__(self, logger):
        self._logger = logger
        self._proc = None
        self._command = ''
        self._buffer = b''

    def _ensure(self, command):
        if self._proc is not None and self._proc.poll() is None and self._command == command:
            return self._proc
        self.close()
        self._command = command
        self._buffer = b''
        try:
            self._proc = subprocess.Popen(
                shlex.split(command),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=None,
            )
        except OSError as exc:
            self._proc = None
            raise ServeBackendError(f'cannot start persistent backend: {exc}') from exc
        self._logger.info('persistent relocalization backend started: %s', command)
        return self._proc

    def request(self, command, payload, timeout_sec):
        proc = self._ensure(command)
        line = json.dumps(payload, ensure_ascii=False) + '\n'
        try:
            if proc.stdin is None:
                raise OSError('stdin pipe unavailable')
            proc.stdin.write(line.encode('utf-8'))
            proc.stdin.flush()
        except OSError as exc:
            self.close()
            raise ServeBackendError(f'persistent backend stdin closed: {exc}') from exc

        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        stdout = proc.stdout
        if stdout is None:
            self.close()
            raise ServeBackendError('persistent backend stdout pipe unavailable')
        while True:
            newline = self._buffer.find(b'\n')
            if newline >= 0:
                payload_bytes = self._buffer[:newline]
                self._buffer = self._buffer[newline + 1:]
                text = payload_bytes.decode('utf-8', 'replace').strip()
                if not text:
                    continue
                try:
                    return json.loads(text)
                except json.JSONDecodeError as exc:
                    raise ServeBackendError(
                        f'persistent backend returned non-JSON output: {text[:200]!r}') from exc
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                self.close()
                raise ServeBackendError('persistent backend response timed out')
            try:
                ready, _, _ = select.select([stdout], [], [], remaining)
            except (OSError, ValueError) as exc:
                self.close()
                raise ServeBackendError(f'persistent backend pipe error: {exc}') from exc
            if not ready:
                continue
            chunk = os.read(stdout.fileno(), 1 << 16)
            if not chunk:
                self.close()
                raise ServeBackendError('persistent backend exited without a response')
            self._buffer += chunk

    def close(self):
        proc, self._proc = self._proc, None
        self._command = ''
        self._buffer = b''
        if proc is None:
            return
        try:
            if proc.stdin is not None:
                proc.stdin.close()
        except OSError:
            pass
        try:
            proc.terminate()
        except OSError:
            pass
        try:
            proc.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            try:
                proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pass


class GlobalRelocalization(Node):
    def __init__(self):
        super().__init__('agt_global_relocalization')
        p = self.declare_parameter
        p('scan_topic', '/agt/livox/points')
        p('request_topic', '/agt/relocalization/request')
        p('output_pose_topic', '/agt/relocalization/pose')
        p('status_topic', '/agt/global_relocalization/status')
        p('map_frame', 'map')
        p('query_frame', 'base_link')
        # Formal PGO-map contract: the stored map and formal poses are body
        # frame products, therefore the query must use mapping-era T_body_livox.
        # base_link remains an explicit compatibility mode only.
        p('relocalization_query_frame_mode', 'mapping_body')
        # Keep the BBS candidate pose and query cloud in the formal PGO body
        # contract by default.  base_link is an explicit deprecated fallback.
        p('bbs_query_frame_mode', 'mapping_body')
        p('mapping_body_livox_translation', [-0.011, -0.02329, 0.04412])
        p('mapping_body_livox_quaternion_xyzw', [0.0, 0.0, 0.0, 1.0])
        # Vehicle-mount conversion is derived from the same Batch-LIO runtime
        # config and robot_state_publisher TF used by the local odometry path.
        p('batch_lio_config_file', '')
        p('mount_lidar_frame', 'livox_frame')
        p('mount_base_frame', 'base_link')
        p('tf_timeout_sec', 0.10)
        p('follow_map_manager', True)
        p('map_status_topic', '/agt/map/status')
        p('sdk_command', '')
        p('candidate_sdk_command', '')
        # Persistent native backend: one process keeps the loaded global map,
        # Polar Context database and BBS voxel hierarchy resident across
        # relocalization requests. Transport failures fall back to the one-shot
        # command templates below.
        p('persistent_backend', True)
        p(
            'candidate_sdk_serve_command',
            'ros2 run agt_global_relocalization_native candidate_bbs_gicp_localizer --serve')
        p('sdk_serve_command',
          'ros2 run agt_global_relocalization_native bbs_gicp_localizer --serve')
        p('backend_restart_limit', 3)
        # Values sent to the persistent backend. Keep them aligned with the
        # one-shot command templates until those templates are retired.
        p('backend_threads', 8)
        p('backend_map_leaf', 0.35)
        p('backend_scan_leaf', 0.35)
        p('backend_bbs_score_threshold', 0.05)
        p('backend_roll_pitch_range_deg', 0.0)
        p('backend_candidate_xy_radius', 4.0)
        p('backend_candidate_z_radius', 2.0)
        p('backend_candidate_yaw_range_deg', 0.0)
        p('backend_candidate_top_k', 2)
        p('backend_descriptor_prefilter', 40)
        p('backend_per_candidate_timeout_sec', 8.0)
        p('backend_gicp_max_corr', 2.0)
        p('global_map', '')
        p('relocalization_assets', '')
        p('backend_local_map_radius_xy', 35.0)
        p('backend_local_map_half_height', 8.0)
        p('backend_min_local_map_points', 800)
        p('work_dir', '~/.ros/agt_global_relocalization')
        p('sdk_timeout_sec', 10.0)
        p('accumulate_clouds', 5)
        p('min_points', 2000)
        p('max_points', 250000)
        p('query_min_range_m', 0.5)
        p('query_max_range_m', 30.0)
        p('query_voxel_leaf_m', 0.25)
        p('require_stationary', True)
        p('local_odom_topic', '/agt/odometry/local')
        p('odom_freshness_sec', 0.50)
        p('stationary_linear_threshold_mps', 0.05)
        p('stationary_angular_threshold_rps', 0.08)
        p('min_score', 0.50)
        p('max_fitness', 1.00)
        p('min_overlap', 0.20)
        p('best_position_std_m', 0.15)
        p('worst_position_std_m', 0.80)
        p('best_yaw_std_deg', 3.0)
        p('worst_yaw_std_deg', 15.0)
        p('auto_request', False)
        # Opt-in P2.15 diagnostic capture. Empty keeps normal runtime behavior.
        p('cloud_contract_capture_dir', '')

        self.clouds = deque(maxlen=max(1, int(self.get_parameter('accumulate_clouds').value)))
        self.busy = False
        self.auto_requested = False
        self.auto_timer = None
        self.latest_odom = None
        self.latest_odom_rx_ns = 0
        self.latest_motion = None
        self.active_map_status = None
        self.last_query_raw_points = 0
        self.last_query_cloud_contract = None
        self._base_link_compatibility_warned = False
        self._body_aligned_alias_warned = False
        self._body_to_base_cache = None
        self._serve = _ServeBackend(self.get_logger())
        self._serve_failures = 0
        self._serve_disabled = False
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, self.get_parameter('output_pose_topic').value, 10)
        self.status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 10)
        self.query_pub = self.create_publisher(PointCloud2, '/agt/relocalization/query_cloud', 10)
        self.coarse_cloud_pub = self.create_publisher(PointCloud2, '/agt/relocalization/coarse_aligned_cloud', 10)
        self.aligned_cloud_pub = self.create_publisher(PointCloud2, '/agt/relocalization/aligned_cloud', 10)
        self.coarse_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/agt/relocalization/coarse_pose', 10)
        self.create_subscription(PointCloud2, self.get_parameter('scan_topic').value, self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('local_odom_topic').value, self.on_odom, 50)
        self.create_subscription(Empty, self.get_parameter('request_topic').value, self.on_request, 10)

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            MapStatus,
            self.get_parameter('map_status_topic').value,
            self.on_map_status,
            map_qos,
        )

    def destroy_node(self):
        try:
            self._serve.close()
        except Exception as exc:  # noqa: BLE001 - shutdown must not throw
            self.get_logger().warning(f'closing persistent backend failed: {exc}')
        super().destroy_node()

    def on_cloud(self, msg):
        self.clouds.append(msg)
        if (bool(self.get_parameter('auto_request').value)
                and not self.auto_requested
                and len(self.clouds) >= int(self.get_parameter('accumulate_clouds').value)):
            self.auto_requested = True
            self.auto_timer = self.create_timer(0.5, self._auto_request)

    def _auto_request(self):
        if self.clouds and not self.busy:
            self.auto_timer.cancel()
            self.on_request(Empty())

    def _rearm_auto_request(self, clear_clouds=True):
        """Allow a fresh automatic attempt after any precondition/backend failure.

        The auto timer is one-shot in practice: _auto_request() cancels it before
        calling on_request(). Therefore every early return must clear the
        auto_requested latch, otherwise a transient moving/stale/no-cloud gate
        permanently disables automatic relocalization until node restart.
        """
        if self.auto_timer is not None:
            self.auto_timer.cancel()
            self.auto_timer = None
        if clear_clouds:
            self.clouds.clear()
        self.auto_requested = False

    def on_map_status(self, msg):
        previous_generation = int(self.active_map_status.generation) if self.active_map_status else -1
        self.active_map_status = msg
        if msg.active and int(msg.generation) != previous_generation:
            self._rearm_auto_request(clear_clouds=True)
            self.get_logger().info(
                f'Following active map {msg.map_id}/{msg.map_version} generation={msg.generation}')

    @staticmethod
    def motion_metrics(msg):
        t = msg.twist.twist
        linear = math.sqrt(t.linear.x*t.linear.x + t.linear.y*t.linear.y + t.linear.z*t.linear.z)
        angular = math.sqrt(t.angular.x*t.angular.x + t.angular.y*t.angular.y + t.angular.z*t.angular.z)
        return linear, angular

    @staticmethod
    def pose_delta_motion(previous, current):
        if previous is None:
            return None
        prev_ns = int(previous.header.stamp.sec) * 1_000_000_000 + int(previous.header.stamp.nanosec)
        curr_ns = int(current.header.stamp.sec) * 1_000_000_000 + int(current.header.stamp.nanosec)
        dt = (curr_ns - prev_ns) / 1e9
        if dt <= 1e-4 or dt > 1.0:
            return None
        p0, p1 = previous.pose.pose.position, current.pose.pose.position
        dx, dy, dz = p1.x-p0.x, p1.y-p0.y, p1.z-p0.z
        linear = math.sqrt(dx*dx + dy*dy + dz*dz) / dt
        q0, q1 = previous.pose.pose.orientation, current.pose.pose.orientation
        a = (q0.x,q0.y,q0.z,q0.w)
        b = (q1.x,q1.y,q1.z,q1.w)
        na = math.sqrt(sum(v*v for v in a))
        nb = math.sqrt(sum(v*v for v in b))
        if na <= 1e-12 or nb <= 1e-12:
            return None
        dot = abs(sum(x*y for x,y in zip(a,b)) / (na*nb))
        dot = min(1.0, max(-1.0, dot))
        return linear, 2.0 * math.acos(dot) / dt

    def on_odom(self, msg):
        previous = self.latest_odom
        first_odom = previous is None
        pose_motion = self.pose_delta_motion(previous, msg)
        twist_motion = self.motion_metrics(msg)
        self.latest_odom = msg
        self.latest_odom_rx_ns = self.get_clock().now().nanoseconds
        if pose_motion is None:
            self.latest_motion = None
        else:
            self.latest_motion = (max(twist_motion[0], pose_motion[0]),
                                  max(twist_motion[1], pose_motion[1]))
        if bool(self.get_parameter('require_stationary').value):
            moving = self.latest_motion is None or (
                self.latest_motion[0] > float(self.get_parameter('stationary_linear_threshold_mps').value)
                or self.latest_motion[1] > float(self.get_parameter('stationary_angular_threshold_rps').value)
            )
            if first_odom or moving:
                self.clouds.clear()

    def status(self, state, detail='', **extra):
        m = String()
        payload = {'state': state, 'detail': detail}
        payload.update(extra)
        m.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(m)
        self.get_logger().info(m.data)

    def stationary_gate(self):
        if not bool(self.get_parameter('require_stationary').value):
            return True, 'stationary gate disabled'
        if self.latest_odom is None or self.latest_odom_rx_ns <= 0:
            return False, 'no local odometry available for stationary gate'
        age = (self.get_clock().now().nanoseconds - self.latest_odom_rx_ns) / 1e9
        if age > float(self.get_parameter('odom_freshness_sec').value):
            return False, f'local odometry stale: {age:.3f}s'
        if self.latest_motion is None:
            return False, 'local odometry motion estimate is not ready'
        linear, angular = self.latest_motion
        if linear > float(self.get_parameter('stationary_linear_threshold_mps').value):
            return False, f'robot moving: linear={linear:.3f}m/s'
        if angular > float(self.get_parameter('stationary_angular_threshold_rps').value):
            return False, f'robot rotating: angular={angular:.3f}rad/s'
        return True, f'stationary linear={linear:.3f}m/s angular={angular:.3f}rad/s'

    def on_request(self, _msg):
        if self.busy:
            self.status('BUSY', 'relocalization already running')
            return
        if not self.clouds:
            self.status('FAILED', 'no stationary PointCloud2 scan available yet')
            if bool(self.get_parameter('auto_request').value):
                self._rearm_auto_request(clear_clouds=True)
            return
        stationary, detail = self.stationary_gate()
        if not stationary:
            self.status('FAILED', detail)
            if bool(self.get_parameter('auto_request').value):
                self._rearm_auto_request(clear_clouds=True)
            return
        self.busy = True
        succeeded = False
        try:
            self.status('QUERY_READY', 'stationary query is ready')
            self.run_once()
            succeeded = True
        except Exception as exc:
            self.status('REJECTED', str(exc))
        finally:
            self.busy = False
            if bool(self.get_parameter('auto_request').value) and not succeeded:
                self._rearm_auto_request(clear_clouds=True)

    @staticmethod
    def _normalized_xyzw(values, name):
        if len(values) != 4:
            raise RuntimeError(f'{name} must contain exactly four xyzw values')
        qx, qy, qz, qw = (float(v) for v in values)
        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
        if norm <= 1e-12:
            raise RuntimeError(f'{name} has zero quaternion')
        return qx/norm, qy/norm, qz/norm, qw/norm

    @staticmethod
    def _rotate_xyz(x, y, z, q):
        qx, qy, qz, qw = q
        tx = 2.0 * (qy*z - qz*y)
        ty = 2.0 * (qz*x - qx*z)
        tz = 2.0 * (qx*y - qy*x)
        return (x + qw*tx + (qy*tz - qz*ty),
                y + qw*ty + (qz*tx - qx*tz),
                z + qw*tz + (qx*ty - qy*tx))

    @staticmethod
    def _rotation_matrix_xyzw(qx, qy, qz, qw):
        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
        if norm <= 1e-12:
            raise RuntimeError('invalid zero quaternion')
        qx, qy, qz, qw = qx/norm, qy/norm, qz/norm, qw/norm
        return np.array([
            [1.0 - 2.0*(qy*qy + qz*qz), 2.0*(qx*qy - qz*qw), 2.0*(qx*qz + qy*qw)],
            [2.0*(qx*qy + qz*qw), 1.0 - 2.0*(qx*qx + qz*qz), 2.0*(qy*qz - qx*qw)],
            [2.0*(qx*qz - qy*qw), 2.0*(qy*qz + qx*qw), 1.0 - 2.0*(qx*qx + qy*qy)],
        ])

    @staticmethod
    def compose_pose(first, second):
        """Compose T_ac = T_ab * T_bc; pose dictionaries use xyzw quaternions."""
        fq = GlobalRelocalization._normalized_xyzw(
            (first['qx'], first['qy'], first['qz'], first['qw']), 'first quaternion')
        sq = GlobalRelocalization._normalized_xyzw(
            (second['qx'], second['qy'], second['qz'], second['qw']), 'second quaternion')
        rx, ry, rz = GlobalRelocalization._rotate_xyz(second['x'], second['y'], second['z'], fq)
        ax, ay, az, aw = fq
        bx, by, bz, bw = sq
        q = (aw*bx + ax*bw + ay*bz - az*by,
             aw*by - ax*bz + ay*bw + az*bx,
             aw*bz + ax*by - ay*bx + az*bw,
             aw*bw - ax*bx - ay*by - az*bz)
        q = GlobalRelocalization._normalized_xyzw(q, 'composed quaternion')
        return {'x': first['x'] + rx, 'y': first['y'] + ry, 'z': first['z'] + rz,
                'qx': q[0], 'qy': q[1], 'qz': q[2], 'qw': q[3]}

    @staticmethod
    def inverse_pose(pose):
        q = GlobalRelocalization._normalized_xyzw(
            (pose['qx'], pose['qy'], pose['qz'], pose['qw']), 'pose quaternion')
        iq = (-q[0], -q[1], -q[2], q[3])
        tx, ty, tz = GlobalRelocalization._rotate_xyz(-pose['x'], -pose['y'], -pose['z'], iq)
        return {'x': tx, 'y': ty, 'z': tz, 'qx': iq[0], 'qy': iq[1], 'qz': iq[2], 'qw': iq[3]}

    @staticmethod
    def normalize_query_frame_mode(mode):
        """Return the canonical query-frame mode without changing pose math."""
        mode = str(mode).strip()
        if mode == 'body_aligned':
            return 'mapping_body', 'body_aligned'
        if mode in ('mapping_body', 'base_link'):
            return mode, ''
        raise RuntimeError(
            'relocalization_query_frame_mode must be mapping_body or base_link '
            '(body_aligned is a deprecated alias)')

    def query_frame_contract(self):
        configured = str(self.get_parameter('relocalization_query_frame_mode').value).strip()
        mode, alias = self.normalize_query_frame_mode(configured)
        if alias and not self._body_aligned_alias_warned:
            self.get_logger().warning(
                'relocalization_query_frame_mode=body_aligned is deprecated; '
                'use mapping_body for formal PGO map packages')
            self._body_aligned_alias_warned = True
        if mode == 'base_link':
            if not self._base_link_compatibility_warned:
                self.get_logger().warning(
                    'relocalization_query_frame_mode=base_link is deprecated for '
                    'formal PGO map packages; migrate to mapping_body')
                self._base_link_compatibility_warned = True
            return mode, str(self.get_parameter('query_frame').value), None
        t = list(self.get_parameter('mapping_body_livox_translation').value)
        if len(t) != 3:
            raise RuntimeError('mapping_body_livox_translation must contain exactly three values')
        q = self._normalized_xyzw(
            list(self.get_parameter('mapping_body_livox_quaternion_xyzw').value),
            'mapping_body_livox_quaternion_xyzw')
        return mode, 'body', {'x': float(t[0]), 'y': float(t[1]), 'z': float(t[2]),
                               'qx': q[0], 'qy': q[1], 'qz': q[2], 'qw': q[3]}

    def body_to_base_pose(self):
        """Resolve T_body_base from canonical internal + physical mount sources."""
        if self._body_to_base_cache is not None:
            return dict(self._body_to_base_cache)

        config_path = os.path.expanduser(
            str(self.get_parameter('batch_lio_config_file').value).strip())
        if not config_path:
            raise RuntimeError(
                'batch_lio_config_file is required to derive body->base_link')
        t_body_lidar, q_body_lidar = load_batch_lio_body_to_lidar(config_path)

        lidar_frame = str(self.get_parameter('mount_lidar_frame').value).strip()
        base_frame = str(self.get_parameter('mount_base_frame').value).strip()
        if not lidar_frame or not base_frame:
            raise RuntimeError('mount_lidar_frame and mount_base_frame must not be empty')

        try:
            # target=lidar, source=base -> T_lidar_base from the calibrated
            # robot_description chain. Time(0) is intentional for static TF.
            tf = self.tf_buffer.lookup_transform(
                lidar_frame,
                base_frame,
                Time(),
                timeout=Duration(
                    seconds=float(self.get_parameter('tf_timeout_sec').value)),
            )
        except TransformException as exc:
            raise RuntimeError(
                f'physical mount TF {lidar_frame} <- {base_frame} unavailable: {exc}'
            ) from exc

        t_lidar_base, q_lidar_base = transform_msg_to_tuple(tf.transform)
        t_body_base, q_body_base = compose_mount_transform(
            t_body_lidar, q_body_lidar, t_lidar_base, q_lidar_base)
        self._body_to_base_cache = {
            'x': t_body_base[0], 'y': t_body_base[1], 'z': t_body_base[2],
            'qx': q_body_base[0], 'qy': q_body_base[1],
            'qz': q_body_base[2], 'qw': q_body_base[3],
        }
        self.get_logger().info(
            f'Resolved relocalization body->{base_frame} from Batch-LIO T_body_lidar + '
            f'robot_description {lidar_frame}<- {base_frame}: '
            f't=[{t_body_base[0]:.6f}, {t_body_base[1]:.6f}, {t_body_base[2]:.6f}] '
            f'q=[{q_body_base[0]:.9f}, {q_body_base[1]:.9f}, '
            f'{q_body_base[2]:.9f}, {q_body_base[3]:.9f}]'
        )
        return dict(self._body_to_base_cache)

    def query_pose_to_base_pose(self, query_pose, mode):
        """Convert native T_map_query to the ROS T_map_base boundary contract."""
        if mode == 'base_link':
            return dict(query_pose)
        if mode == 'mapping_body':
            return self.compose_pose(query_pose, self.body_to_base_pose())
        raise RuntimeError(f'unsupported query pose conversion mode: {mode!r}')

    @staticmethod
    def _cloud_xyz_intensity(cloud):
        """Read a PointCloud2 into an (N, 4) float64 x/y/z/intensity array."""
        names = {field.name for field in cloud.fields}
        requested = ('x', 'y', 'z', 'intensity') if 'intensity' in names else ('x', 'y', 'z')
        read_numpy = getattr(point_cloud2, 'read_points_numpy', None)
        columns = None
        if read_numpy is not None:
            try:
                data = read_numpy(cloud, field_names=requested, skip_nans=False)
                if isinstance(data, np.ndarray) and data.dtype.names:
                    if data.size == 0:
                        columns = np.zeros((0, len(requested)), dtype=np.float64)
                    else:
                        columns = np.stack([data[name] for name in requested], axis=1)
                else:
                    arr = np.asarray(data)
                    if arr.ndim == 2 and arr.shape[1] == len(requested):
                        columns = arr
            except Exception:  # noqa: BLE001 - older sensor_msgs_py versions
                columns = None
        if columns is None:
            rows = [tuple(map(float, row)) for row in
                    point_cloud2.read_points(cloud, field_names=requested, skip_nans=False)]
            columns = np.asarray(rows, dtype=np.float64) if rows else \
                np.zeros((0, len(requested)), dtype=np.float64)
        columns = np.asarray(columns, dtype=np.float64)
        if columns.ndim != 2 or columns.shape[1] == 0:
            raise RuntimeError('relocalization scan has an unsupported PointCloud2 layout')
        if columns.shape[1] == 3:
            columns = np.hstack([columns, np.zeros((columns.shape[0], 1), dtype=np.float64)])
        return columns

    def merged_points(self):
        capture_contract = bool(str(self.get_parameter('cloud_contract_capture_dir').value).strip())
        max_points = int(self.get_parameter('max_points').value)
        min_range = float(self.get_parameter('query_min_range_m').value)
        max_range = float(self.get_parameter('query_max_range_m').value)
        min_range_sq = min_range * min_range
        max_range_sq = max_range * max_range
        voxel_leaf = float(self.get_parameter('query_voxel_leaf_m').value)
        mode, query_frame, fixed_transform = self.query_frame_contract()
        timeout = Duration(seconds=float(self.get_parameter('tf_timeout_sec').value))

        chunks = []
        raw_chunks = []
        transform_records = []
        total = 0

        for cloud in list(self.clouds):
            if not cloud.header.frame_id:
                raise RuntimeError('relocalization scan has empty frame_id')
            if fixed_transform is None:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        query_frame,
                        cloud.header.frame_id,
                        Time.from_msg(cloud.header.stamp),
                        timeout=timeout,
                    )
                except TransformException as exc:
                    raise RuntimeError(
                        f'cannot transform relocalization scan {cloud.header.frame_id} -> {query_frame}: {exc}'
                    ) from exc
                rotation = self._rotation_matrix_xyzw(
                    transform.transform.rotation.x, transform.transform.rotation.y,
                    transform.transform.rotation.z, transform.transform.rotation.w)
                translation = np.array([
                    transform.transform.translation.x,
                    transform.transform.translation.y,
                    transform.transform.translation.z,
                ], dtype=np.float64)
                if capture_contract:
                    tr = transform.transform.translation
                    qr = transform.transform.rotation
                    transform_records.append({
                        'source_frame': cloud.header.frame_id,
                        'target_frame': query_frame,
                        'stamp_ns': int(cloud.header.stamp.sec) * 1_000_000_000 + int(cloud.header.stamp.nanosec),
                        'translation': [tr.x, tr.y, tr.z],
                        'quaternion_xyzw': [qr.x, qr.y, qr.z, qr.w],
                    })
            else:
                rotation = self._rotation_matrix_xyzw(
                    fixed_transform['qx'], fixed_transform['qy'],
                    fixed_transform['qz'], fixed_transform['qw'])
                translation = np.array(
                    [fixed_transform['x'], fixed_transform['y'], fixed_transform['z']],
                    dtype=np.float64)
                if capture_contract:
                    transform_records.append({
                        'source_frame': cloud.header.frame_id,
                        'target_frame': query_frame,
                        'stamp_ns': int(cloud.header.stamp.sec) * 1_000_000_000 + int(cloud.header.stamp.nanosec),
                        'source': 'mapping-era parameter T_body_livox',
                        'translation': [fixed_transform['x'], fixed_transform['y'], fixed_transform['z']],
                        'quaternion_xyzw': [fixed_transform['qx'], fixed_transform['qy'],
                                            fixed_transform['qz'], fixed_transform['qw']],
                    })

            points = self._cloud_xyz_intensity(cloud)
            if points.shape[0] == 0:
                continue
            xyz = points[:, :3]
            finite = np.isfinite(xyz).all(axis=1)
            range_sq = np.einsum('ij,ij->i', xyz, xyz)
            mask = finite & (range_sq >= min_range_sq) & (range_sq <= max_range_sq)
            selected = points[mask]
            if selected.shape[0] == 0:
                continue
            if capture_contract:
                raw_chunks.append(selected.copy())
            transformed = selected[:, :3] @ rotation.T + translation
            chunks.append(np.hstack([transformed, selected[:, 3:4]]))
            total += int(selected.shape[0])
            if total >= max_points:
                break

        if chunks:
            rows = np.vstack(chunks)[:max_points]
        else:
            rows = np.zeros((0, 4), dtype=np.float64)
        self.last_query_raw_points = int(rows.shape[0])

        if capture_contract:
            raw = np.vstack(raw_chunks)[:max_points] if raw_chunks else np.zeros((0, 4))
            self.last_query_cloud_contract = {
                'query_frame': query_frame,
                'raw_rows': raw.tolist(),
                'transformed_rows': rows.tolist(),
                'transforms': transform_records,
            }

        if voxel_leaf <= 0.0 or rows.shape[0] == 0:
            return rows
        keys = np.floor(rows[:, :3] / voxel_leaf).astype(np.int64)
        _, first_index = np.unique(keys, axis=0, return_index=True)
        return rows[np.sort(first_index)]

    @staticmethod
    def cloud_message(rows, stamp, frame):
        rows = np.asarray(rows, dtype=np.float32).reshape(-1, 4)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.height = 1
        msg.width = int(rows.shape[0])
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * msg.width
        msg.is_dense = True
        msg.data = np.ascontiguousarray(rows, dtype=np.float32).tobytes()
        return msg

    @staticmethod
    def apply_pose(rows, xyz, q):
        rows = np.asarray(rows, dtype=np.float64)
        if rows.shape[0] == 0:
            return rows.copy()
        rotation = GlobalRelocalization._rotation_matrix_xyzw(q[0], q[1], q[2], q[3])
        out = rows.copy()
        out[:, :3] = rows[:, :3] @ rotation.T + np.asarray(xyz, dtype=np.float64)
        return out

    @staticmethod
    def write_ascii_pcd(path: Path, rows):
        rows = np.asarray(rows, dtype=np.float64).reshape(-1, 4)
        with path.open('w', encoding='utf-8') as f:
            f.write('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n')
            f.write('TYPE F F F F\nCOUNT 1 1 1 1\n')
            f.write(f'WIDTH {rows.shape[0]}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n')
            f.write(f'POINTS {rows.shape[0]}\nDATA ascii\n')
            np.savetxt(f, rows, fmt='%.6f %.6f %.6f %.3f')

    def resolve_map_inputs(self):
        global_map = os.path.expanduser(str(self.get_parameter('global_map').value)).strip()
        assets_dir = os.path.expanduser(str(self.get_parameter('relocalization_assets').value)).strip()
        map_id = ''
        map_version = ''
        generation = 0

        if bool(self.get_parameter('follow_map_manager').value):
            msg = self.active_map_status
            if msg is not None and msg.active:
                if msg.localization_map_pcd:
                    global_map = msg.localization_map_pcd
                if msg.relocalization_assets_path:
                    assets_dir = msg.relocalization_assets_path
                map_id = msg.map_id
                map_version = msg.map_version
                generation = int(msg.generation)

        return global_map, assets_dir, map_id, map_version, generation

    def verify_map_snapshot(self, map_id, map_version, generation):
        if not bool(self.get_parameter('follow_map_manager').value):
            return
        if generation <= 0:
            return
        current = self.active_map_status
        if current is None or not current.active:
            raise RuntimeError('active map disappeared during relocalization; result discarded')
        if (
            int(current.generation) != generation
            or current.map_id != map_id
            or current.map_version != map_version
        ):
            raise RuntimeError(
                'active map changed during relocalization; old-map result discarded '
                f'(started={map_id}/{map_version}@{generation}, '
                f'current={current.map_id}/{current.map_version}@{int(current.generation)})'
            )

    def _backend_payload(self, scan_pcd, global_map, assets_dir, timeout,
                         use_candidate, bbs_mode, base_from_body):
        payload = {
            'op': 'localize',
            'map': str(global_map),
            'scan': str(scan_pcd),
            'assets_dir': str(assets_dir),
            'timeout_sec': float(timeout),
            'local_map_radius_xy': float(
                self.get_parameter('backend_local_map_radius_xy').value),
            'local_map_half_height': float(
                self.get_parameter('backend_local_map_half_height').value),
            'min_local_map_points': int(
                self.get_parameter('backend_min_local_map_points').value),
            'threads': int(self.get_parameter('backend_threads').value),
        }
        if use_candidate:
            payload.update({
                'map_leaf': float(self.get_parameter('backend_map_leaf').value),
                'scan_leaf': float(self.get_parameter('backend_scan_leaf').value),
                'bbs_score_threshold': float(
                    self.get_parameter('backend_bbs_score_threshold').value),
                'roll_pitch_range_deg': float(
                    self.get_parameter('backend_roll_pitch_range_deg').value),
                'candidate_xy_radius': float(
                    self.get_parameter('backend_candidate_xy_radius').value),
                'candidate_z_radius': float(
                    self.get_parameter('backend_candidate_z_radius').value),
                'candidate_yaw_range_deg': float(
                    self.get_parameter('backend_candidate_yaw_range_deg').value),
                'candidate_top_k': int(
                    self.get_parameter('backend_candidate_top_k').value),
                'descriptor_prefilter': int(
                    self.get_parameter('backend_descriptor_prefilter').value),
                'per_candidate_timeout': float(
                    self.get_parameter('backend_per_candidate_timeout_sec').value),
                'gicp_max_corr': float(
                    self.get_parameter('backend_gicp_max_corr').value),
                'bbs_query_frame_mode': bbs_mode,
                'base_from_body_tx': float(base_from_body['x']),
                'base_from_body_ty': float(base_from_body['y']),
                'base_from_body_tz': float(base_from_body['z']),
                'base_from_body_qx': float(base_from_body['qx']),
                'base_from_body_qy': float(base_from_body['qy']),
                'base_from_body_qz': float(base_from_body['qz']),
                'base_from_body_qw': float(base_from_body['qw']),
            })
        return payload

    def run_once(self):
        mode, query_frame, _fixed_transform = self.query_frame_contract()
        bbs_mode, _alias = self.normalize_query_frame_mode(
            str(self.get_parameter('bbs_query_frame_mode').value).strip())
        if mode != bbs_mode:
            raise RuntimeError(
                'relocalization_query_frame_mode and bbs_query_frame_mode must match; '
                'refusing to mix query and candidate pose frames; '
                f'got {mode!r} and {bbs_mode!r}')
        rows = self.merged_points()
        min_points = int(self.get_parameter('min_points').value)
        if len(rows) < min_points:
            raise RuntimeError(f'not enough scan points: {len(rows)} < {min_points}')
        stamp = self.clouds[-1].header.stamp
        self.query_pub.publish(self.cloud_message(
            rows, stamp, query_frame))

        global_map, assets_dir, map_id, map_version, generation = self.resolve_map_inputs()
        fallback_command = str(self.get_parameter('sdk_command').value).strip()
        candidate_command = str(self.get_parameter('candidate_sdk_command').value).strip()
        candidate_db = Path(assets_dir) / 'polar_context.db' if assets_dir else None
        use_candidate_backend = bool(candidate_command and candidate_db and candidate_db.is_file())
        command_template = candidate_command if use_candidate_backend else fallback_command
        backend_name = 'polar_context_bbs_gicp' if use_candidate_backend else 'whole_map_bbs_gicp'
        if not command_template:
            raise RuntimeError('relocalization backend command is empty')
        if not global_map or not Path(global_map).is_file():
            raise RuntimeError(f'global_map not found: {global_map!r}')
        if assets_dir and not Path(assets_dir).is_dir():
            raise RuntimeError(f'relocalization_assets directory not found: {assets_dir!r}')

        # The candidate backend needs T_base_body in base_link compatibility
        # mode to convert formal T_map_body candidates before matching. In
        # mapping_body mode it is harmless but keeping the same derived value
        # makes the backend contract deterministic in both modes.
        base_from_body = self.inverse_pose(self.body_to_base_pose())

        work = Path(os.path.expanduser(str(self.get_parameter('work_dir').value)))
        work.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='query_', dir=work) as td:
            scan_pcd = Path(td) / 'query_scan.pcd'
            self.write_ascii_pcd(scan_pcd, rows)
            timeout = float(self.get_parameter('sdk_timeout_sec').value)
            self.status(
                'BBS_SEARCHING',
                'calling 3D relocalization backend',
                points=len(rows),
                raw_points=self.last_query_raw_points,
                query_min_range_m=float(self.get_parameter('query_min_range_m').value),
                query_max_range_m=float(self.get_parameter('query_max_range_m').value),
                query_voxel_leaf_m=float(self.get_parameter('query_voxel_leaf_m').value),
                query_frame=query_frame,
                bbs_query_frame_mode=bbs_mode,
                assets=bool(assets_dir),
                backend=backend_name,
                persistent=bool(self.get_parameter('persistent_backend').value),
                map_id=map_id,
                map_version=map_version,
                map_generation=generation,
            )

            result = None
            backend_mode = 'oneshot'
            persistent = bool(self.get_parameter('persistent_backend').value)
            serve_command = (
                str(self.get_parameter('candidate_sdk_serve_command').value).strip()
                if use_candidate_backend
                else str(self.get_parameter('sdk_serve_command').value).strip())
            if persistent and serve_command and not self._serve_disabled:
                payload = self._backend_payload(
                    scan_pcd=scan_pcd,
                    global_map=global_map,
                    assets_dir=assets_dir or '',
                    timeout=timeout,
                    use_candidate=use_candidate_backend,
                    bbs_mode=bbs_mode,
                    base_from_body=base_from_body,
                )
                try:
                    result = self._serve.request(serve_command, payload, timeout + 5.0)
                    backend_mode = 'persistent'
                    self._serve_failures = 0
                except ServeBackendError as exc:
                    self._serve_failures += 1
                    limit = max(1, int(self.get_parameter('backend_restart_limit').value))
                    self.get_logger().warning(
                        f'persistent relocalization backend failed '
                        f'({self._serve_failures}/{limit}): {exc}; '
                        'falling back to the one-shot command')
                    if self._serve_failures >= limit:
                        self._serve_disabled = True
                        self.get_logger().error(
                            'persistent relocalization backend disabled until node restart')

            if result is None:
                assets_arg = f'--assets-dir {shlex.quote(assets_dir)}' if assets_dir else ''
                cmd = command_template.format(
                    scan_pcd=str(scan_pcd),
                    global_map=global_map,
                    timeout_sec=timeout,
                    assets_arg=assets_arg,
                    local_map_radius_xy=float(self.get_parameter('backend_local_map_radius_xy').value),
                    local_map_half_height=float(self.get_parameter('backend_local_map_half_height').value),
                    min_local_map_points=int(self.get_parameter('backend_min_local_map_points').value),
                    bbs_query_frame_mode=bbs_mode,
                    base_from_body_tx=base_from_body['x'],
                    base_from_body_ty=base_from_body['y'],
                    base_from_body_tz=base_from_body['z'],
                    base_from_body_qx=base_from_body['qx'],
                    base_from_body_qy=base_from_body['qy'],
                    base_from_body_qz=base_from_body['qz'],
                    base_from_body_qw=base_from_body['qw'],
                )
                proc = subprocess.run(shlex.split(cmd), capture_output=True, text=True, timeout=timeout, check=False)
                if proc.returncode != 0:
                    detail = proc.stderr.strip() or proc.stdout.strip() or 'no backend diagnostics'
                    raise RuntimeError(f'backend returned {proc.returncode}: {detail}')
                try:
                    result = json.loads(proc.stdout.strip().splitlines()[-1])
                except Exception as exc:
                    raise RuntimeError(f'backend stdout must end with JSON result: {exc}') from exc

        # A map switch invalidates the semantic frame of the pose even when the
        # backend computation itself succeeded. Never publish an old-map pose.
        self.verify_map_snapshot(map_id, map_version, generation)

        if not bool(result.get('success', False)):
            raise RuntimeError(str(result.get('message', 'backend reported failure')))
        self.status('BBS_COARSE_FOUND', 'BBS coarse pose found')
        score = float(result.get('score', 0.0))
        fitness = float(result.get('fitness', math.inf))
        overlap = float(result.get('overlap', 0.0))
        if score < float(self.get_parameter('min_score').value):
            raise RuntimeError(f'score gate failed: {score:.3f}')
        if fitness > float(self.get_parameter('max_fitness').value):
            raise RuntimeError(f'fitness gate failed: {fitness:.3f}')
        if overlap < float(self.get_parameter('min_overlap').value):
            raise RuntimeError(f'overlap gate failed: {overlap:.3f}')

        q = [float(result[k]) for k in ('qx', 'qy', 'qz', 'qw')]
        qn = math.sqrt(sum(v*v for v in q))
        if qn < 1e-9:
            raise RuntimeError('backend returned invalid quaternion')
        q = [v / qn for v in q]
        query_result = {
            'x': float(result['x']), 'y': float(result['y']), 'z': float(result.get('z', 0.0)),
            'qx': q[0], 'qy': q[1], 'qz': q[2], 'qw': q[3],
        }
        base_result = self.query_pose_to_base_pose(query_result, mode)
        cq = [float(result[k]) for k in ('coarse_qx', 'coarse_qy', 'coarse_qz', 'coarse_qw')]
        cp = [float(result.get(k, 0.0)) for k in ('coarse_x', 'coarse_y', 'coarse_z')]
        coarse_query = {
            'x': cp[0], 'y': cp[1], 'z': cp[2],
            'qx': cq[0], 'qy': cq[1], 'qz': cq[2], 'qw': cq[3],
        }
        coarse_base = self.query_pose_to_base_pose(coarse_query, mode)
        coarse_pose = PoseWithCovarianceStamped()
        coarse_pose.header.stamp = stamp
        coarse_pose.header.frame_id = str(self.get_parameter('map_frame').value)
        coarse_pose.pose.pose.position.x = coarse_base['x']
        coarse_pose.pose.pose.position.y = coarse_base['y']
        coarse_pose.pose.pose.position.z = coarse_base['z']
        coarse_pose.pose.pose.orientation.x = coarse_base['qx']
        coarse_pose.pose.pose.orientation.y = coarse_base['qy']
        coarse_pose.pose.pose.orientation.z = coarse_base['qz']
        coarse_pose.pose.pose.orientation.w = coarse_base['qw']
        self.coarse_pose_pub.publish(coarse_pose)
        self.coarse_cloud_pub.publish(self.cloud_message(
            self.apply_pose(rows, cp, cq), stamp, str(self.get_parameter('map_frame').value)))
        self.status('GICP_REFINING', 'GICP refinement complete; publishing refined pose')

        score01 = min(1.0, max(0.0, score))
        pos_std = self._lerp('worst_position_std_m', 'best_position_std_m', score01)
        yaw_std = math.radians(self._lerp('worst_yaw_std_deg', 'best_yaw_std_deg', score01))

        # Re-check immediately before publication in case a MapStatus callback
        # arrived while the result was passing quality gates.
        self.verify_map_snapshot(map_id, map_version, generation)

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.clouds[-1].header.stamp
        msg.header.frame_id = str(self.get_parameter('map_frame').value)
        msg.pose.pose.position.x = base_result['x']
        msg.pose.pose.position.y = base_result['y']
        msg.pose.pose.position.z = base_result['z']
        msg.pose.pose.orientation.x = base_result['qx']
        msg.pose.pose.orientation.y = base_result['qy']
        msg.pose.pose.orientation.z = base_result['qz']
        msg.pose.pose.orientation.w = base_result['qw']
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = pos_std * pos_std
        cov[21] = cov[28] = math.radians(10.0) ** 2
        cov[35] = yaw_std * yaw_std
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)
        self.aligned_cloud_pub.publish(self.cloud_message(
            self.apply_pose(
                rows,
                [query_result['x'], query_result['y'], query_result['z']],
                q),
            stamp, str(self.get_parameter('map_frame').value)))
        self.status(
            'SUCCEEDED',
            'global base pose published',
            score=score,
            fitness=fitness,
            overlap=overlap,
            position_std_m=pos_std,
            yaw_std_deg=math.degrees(yaw_std),
            map_id=map_id,
            map_version=map_version,
            map_generation=generation,
            query_frame=query_frame,
            bbs_query_frame_mode=bbs_mode,
            refined_pose_T_map_query=query_result,
            published_pose_T_map_base=base_result,
            bbs_elapsed_ms=result.get('bbs_elapsed_ms'),
            backend=backend_name,
            backend_mode=backend_mode,
            map_cache_reused=result.get('map_cache_reused'),
            candidate_patch=result.get('candidate_patch'),
            descriptor_similarity=result.get('descriptor_similarity'),
            descriptor_yaw_seed_deg=result.get('descriptor_yaw_seed_deg'),
            bbs_assets_loaded=result.get('bbs_assets_loaded'),
            gicp_target_points=result.get('gicp_target_points'),
            gicp_full_map_fallback=result.get('gicp_full_map_fallback'),
        )

    def _lerp(self, low_name, high_name, t):
        low = float(self.get_parameter(low_name).value)
        high = float(self.get_parameter(high_name).value)
        return low + (high - low) * t


def main(args=None):
    rclpy.init(args=args)
    node = GlobalRelocalization()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
