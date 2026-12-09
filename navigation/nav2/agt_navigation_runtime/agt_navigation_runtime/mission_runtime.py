from __future__ import annotations

import asyncio
import json
import math
import re
from collections import deque
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from agt_robot_interfaces.action import ExecuteInspectionMission, ExecuteTool
from agt_robot_interfaces.msg import LocalizationStatus, MissionStatus
from agt_robot_interfaces.srv import LoadMission
from camera_gimbal_interfaces.action import AcquireView

from .mission_schema import load_mission
from .record_writer import RecordWriter


def yaw_to_quaternion(yaw: float):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


def quaternion_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def odom_planar_motion_rate(previous: Odometry, current: Odometry, max_dt_sec: float):
    """Return pose-derived planar linear/yaw rates, or None for an invalid interval."""
    prev_ns = Time.from_msg(previous.header.stamp).nanoseconds
    curr_ns = Time.from_msg(current.header.stamp).nanoseconds
    dt = (curr_ns - prev_ns) / 1e9
    if dt <= 1e-4 or dt > max_dt_sec:
        return None

    p0 = previous.pose.pose.position
    p1 = current.pose.pose.position
    linear = math.hypot(p1.x - p0.x, p1.y - p0.y) / dt
    yaw0 = quaternion_to_yaw(previous.pose.pose.orientation)
    yaw1 = quaternion_to_yaw(current.pose.pose.orientation)
    angular = abs(wrap_angle(yaw1 - yaw0)) / dt
    return linear, angular


class MissionRuntime(Node):
    def __init__(self):
        super().__init__('mission_runtime')
        defaults = {
            'global_frame': 'map', 'base_frame': 'base_link',
            'nav_action': '/navigate_to_pose',
            'acquire_view_action': '/camera_gimbal/acquire_view',
            'navsat_topic': '/ins/navsatfix',
            'local_odom_topic': '/agt/odometry/local',
            'hmi_task_request_topic': '/agt/task/request',
            'hmi_task_status_topic': '/agt/task/status',
            'record_root': '~/.ros/agt_inspection_records',
            'nav_server_timeout_sec': 10.0, 'camera_server_timeout_sec': 10.0,
            'tf_lookup_timeout_sec': 0.25, 'rtk_max_age_sec': 1.0,
            'default_point_settle_sec': 1.0,
            'stationary_linear_threshold_mps': 0.03,
            'stationary_angular_threshold_rps': 0.05,
            'stationary_pose_linear_threshold_mps': 0.04,
            'stationary_pose_angular_threshold_rps': 0.06,
            'stationary_pose_max_dt_sec': 1.0,
            'stationary_hold_sec': 0.8,
            'stationary_timeout_sec': 8.0,
            'odom_freshness_sec': 0.5,
            # Localization recovery loop: when the manager leaves LOCALIZED the
            # mission cancels its Nav2 goal, holds position and resumes the same
            # point after the global correction returns.
            'localization_status_topic': '/agt/localization/status',
            'localization_status_stale_sec': 1.0,
            'localization_hold_grace_sec': 1.0,
            'localization_hold_timeout_sec': 30.0,
            'localization_resume_limit': 3,
            # Fleet platform integration: mission upload, tool actuator and
            # the latched emergency stop published by cmd_vel_guard.
            'mission_upload_dir': '~/ros2_ws/agt_data/missions_upload',
            'tool_action': '/agt/tool/execute',
            'tool_server_timeout_sec': 5.0,
            'e_stop_state_topic': '/agt/e_stop/state',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.global_frame = self.get_parameter('global_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.record_root = self.get_parameter('record_root').value
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.rtk_samples = deque(maxlen=300)
        self.latest_local_odom = None
        self.latest_local_odom_rx_ns = 0
        self.previous_motion_odom = None
        self.latest_pose_linear_mps = None
        self.latest_pose_angular_rps = None
        self.latest_pose_motion_rx_ns = 0
        self._loc_state = None
        self._loc_rx_ns = 0
        self._loc_odom_fresh = False
        self._loc_correction_valid = False
        self.pending_hmi_mission = ''
        self.paused = False
        self.cancel_requested = False
        self.active_goal_handle = None
        self.active_nav_goal = None
        self.active_camera_goal = None
        self.active_tool_goal = None
        self.estop_latched = False
        self.mission_info = {
            'mission_id': '', 'state': int(MissionStatus.IDLE),
            'point_id': '', 'point_index': 0, 'point_count': 0,
            'error_code': 0, 'detail': '',
        }

        self.nav_client = ActionClient(self, NavigateToPose, self.get_parameter('nav_action').value)
        self.camera_client = ActionClient(self, AcquireView, self.get_parameter('acquire_view_action').value)
        self.tool_client = ActionClient(self, ExecuteTool, self.get_parameter('tool_action').value)
        self.loopback_client = ActionClient(self, ExecuteInspectionMission, '/agt/mission/execute')
        self.server = ActionServer(
            self, ExecuteInspectionMission, '/agt/mission/execute',
            execute_callback=self.execute_mission,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )
        self.status_pub = self.create_publisher(MissionStatus, '/agt/mission/status', 10)
        self.hmi_status_pub = self.create_publisher(String, self.get_parameter('hmi_task_status_topic').value, 10)
        self.create_subscription(String, self.get_parameter('hmi_task_request_topic').value, self.on_hmi_task_request, 10)
        self.create_subscription(NavSatFix, self.get_parameter('navsat_topic').value, self.on_navsat, 20)
        self.create_subscription(Odometry, self.get_parameter('local_odom_topic').value, self.on_local_odom, 50)
        self.create_subscription(
            LocalizationStatus,
            self.get_parameter('localization_status_topic').value,
            self.on_localization_status,
            20,
        )
        estop_qos = QoSProfile(depth=10)
        estop_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(
            Bool,
            self.get_parameter('e_stop_state_topic').value,
            self.on_estop_state,
            estop_qos,
        )
        self.create_service(Trigger, '/agt/task/start', self.on_hmi_start)
        self.create_service(SetBool, '/agt/task/pause', self.on_task_pause)
        self.create_service(Trigger, '/agt/task/cancel', self.on_hmi_cancel)
        self.create_service(LoadMission, '/agt/mission/load', self.on_load_mission)
        self.create_service(Trigger, '/agt/mission/get_state', self.on_get_state)

    def goal_callback(self, _goal):
        if self.estop_latched:
            self.get_logger().warning('mission goal rejected: emergency stop is latched')
            return GoalResponse.REJECT
        return GoalResponse.REJECT if self.active_goal_handle is not None else GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        self.cancel_requested = True
        self.cancel_active_subgoal()
        return CancelResponse.ACCEPT

    def cancel_active_subgoal(self):
        for handle in (self.active_nav_goal, self.active_camera_goal, self.active_tool_goal):
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().warning(f'failed to forward cancel: {exc}')

    def on_hmi_task_request(self, msg):
        self.pending_hmi_mission = msg.data.strip()
        self.publish_text_status('TASK_LOADED', self.pending_hmi_mission)

    def on_hmi_start(self, _request, response):
        if not self.pending_hmi_mission:
            response.success, response.message = False, 'No task file has been handed off'
            return response
        if self.active_goal_handle is not None:
            response.success, response.message = False, 'A mission is already active'
            return response
        if not self.loopback_client.wait_for_server(timeout_sec=0.2):
            response.success, response.message = False, 'Mission action server unavailable'
            return response
        goal = ExecuteInspectionMission.Goal()
        goal.mission_file = self.pending_hmi_mission
        goal.resume = False
        self.loopback_client.send_goal_async(goal)
        response.success, response.message = True, 'mission accepted for execution'
        return response

    def on_task_pause(self, request, response):
        # Idempotent set-pause: data=true pauses, data=false resumes. Repeated
        # calls keep the requested state instead of toggling.
        self.paused = bool(request.data)
        response.success = True
        response.message = 'paused' if self.paused else 'resumed'
        return response

    def on_hmi_cancel(self, _request, response):
        self.cancel_requested = True
        self.cancel_active_subgoal()
        response.success, response.message = True, 'cancel requested'
        return response

    def on_estop_state(self, msg):
        latched = bool(msg.data)
        if latched and not self.estop_latched:
            self.estop_latched = True
            self.get_logger().error('emergency stop latched; cancelling mission and subgoals')
            self.cancel_requested = True
            self.cancel_active_subgoal()
            self.publish_text_status('ESTOP', 'latched emergency stop; mission aborted')
        elif not latched:
            self.estop_latched = False

    def on_load_mission(self, request, response):
        name = str(request.file_name).strip()
        if (not re.fullmatch(r'[A-Za-z0-9._-]{1,128}', name)
                or not name.endswith(('.yaml', '.yml'))):
            response.success = False
            response.message = 'invalid file_name: use [A-Za-z0-9._-] with .yaml/.yml suffix'
            return response
        upload_dir = Path(str(self.get_parameter('mission_upload_dir').value)).expanduser()
        try:
            upload_dir.mkdir(parents=True, exist_ok=True)
            target = (upload_dir / name).resolve()
            if target.parent != upload_dir.resolve():
                raise ValueError('path escape detected')
            tmp = target.with_name(target.name + '.tmp')
            tmp.write_text(request.mission_yaml, encoding='utf-8')
            mission = load_mission(str(tmp))
            tmp.replace(target)
            self.pending_hmi_mission = str(target)
            self.publish_text_status('TASK_LOADED', str(target))
            response.success = True
            response.mission_file = str(target)
            response.message = f'mission {mission.mission_id} validated ({len(mission.points)} point(s))'
        except Exception as exc:
            response.success = False
            response.message = f'load failed: {exc}'
        return response

    def on_get_state(self, _request, response):
        response.success = True
        response.message = json.dumps(self.mission_info, ensure_ascii=False)
        return response

    def on_navsat(self, msg):
        self.rtk_samples.append((Time.from_msg(msg.header.stamp).nanoseconds, msg))

    def on_local_odom(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        if self.previous_motion_odom is not None:
            rates = odom_planar_motion_rate(
                self.previous_motion_odom,
                msg,
                float(self.get_parameter('stationary_pose_max_dt_sec').value),
            )
            if rates is None:
                self.latest_pose_linear_mps = None
                self.latest_pose_angular_rps = None
                self.latest_pose_motion_rx_ns = 0
            else:
                self.latest_pose_linear_mps, self.latest_pose_angular_rps = rates
                self.latest_pose_motion_rx_ns = now_ns
        self.previous_motion_odom = msg
        self.latest_local_odom = msg
        self.latest_local_odom_rx_ns = now_ns

    def on_localization_status(self, msg):
        self._loc_state = int(msg.state)
        self._loc_odom_fresh = bool(msg.local_odom_fresh)
        self._loc_correction_valid = bool(msg.global_correction_valid)
        self._loc_rx_ns = self.get_clock().now().nanoseconds

    def localization_gate_ok(self):
        now_ns = self.get_clock().now().nanoseconds
        if self._loc_rx_ns <= 0:
            return False
        if (now_ns - self._loc_rx_ns) / 1e9 > float(
                self.get_parameter('localization_status_stale_sec').value):
            return False
        return (
            self._loc_state == LocalizationStatus.STATE_LOCALIZED
            and self._loc_odom_fresh
            and self._loc_correction_valid
        )

    async def wait_for_localization(self, goal_handle, mission, point, index):
        """Hold in place until the localization manager is safely LOCALIZED.

        The cmd_vel guard already fails closed on its own; this wait exists so
        the mission stops *intending* to move, reports the hold to operators
        and resumes the same waypoint after the global correction returns.
        """
        wait_start_ns = self.get_clock().now().nanoseconds
        timeout_sec = float(self.get_parameter('localization_hold_timeout_sec').value)
        while rclpy.ok() and not self.cancel_requested:
            if self.localization_gate_ok():
                return True
            if (self.get_clock().now().nanoseconds - wait_start_ns) / 1e9 > timeout_sec:
                return False
            self.publish_status(
                MissionStatus.PAUSED, mission.mission_id, point.id, index,
                len(mission.points),
                'localization hold: waiting for LOCALIZED', goal_handle=goal_handle)
            await asyncio.sleep(0.2)
        return False

    def publish_status(self, state, mission_id='', point_id='', index=0, count=0,
                       detail='', error_code=0, goal_handle=None):
        msg = MissionStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.state, msg.mission_id, msg.point_id = state, mission_id, point_id
        msg.point_index, msg.point_count = index, count
        msg.detail, msg.error_code = detail, error_code
        self.status_pub.publish(msg)
        text = String()
        text.data = json.dumps({
            'state': int(state), 'mission_id': mission_id, 'point_id': point_id,
            'point_index': index, 'point_count': count, 'detail': detail,
            'error_code': error_code}, ensure_ascii=False)
        self.hmi_status_pub.publish(text)
        self.mission_info = {
            'mission_id': mission_id, 'state': int(state), 'point_id': point_id,
            'point_index': int(index), 'point_count': int(count),
            'error_code': int(error_code), 'detail': detail,
        }
        if goal_handle is not None:
            feedback = ExecuteInspectionMission.Feedback()
            feedback.status = msg
            goal_handle.publish_feedback(feedback)

    def publish_text_status(self, state, detail=''):
        msg = String()
        msg.data = json.dumps({'state': state, 'detail': detail}, ensure_ascii=False)
        self.hmi_status_pub.publish(msg)

    async def wait_while_paused(self, goal_handle, mission, point, index):
        while self.paused and rclpy.ok() and not self.cancel_requested:
            self.publish_status(MissionStatus.PAUSED, mission.mission_id, point.id, index,
                                len(mission.points), 'paused by operator', goal_handle=goal_handle)
            await asyncio.sleep(0.2)

    async def wait_until_stationary(self):
        linear_limit = float(self.get_parameter('stationary_linear_threshold_mps').value)
        angular_limit = float(self.get_parameter('stationary_angular_threshold_rps').value)
        pose_linear_limit = float(self.get_parameter('stationary_pose_linear_threshold_mps').value)
        pose_angular_limit = float(self.get_parameter('stationary_pose_angular_threshold_rps').value)
        hold_sec = float(self.get_parameter('stationary_hold_sec').value)
        timeout_sec = float(self.get_parameter('stationary_timeout_sec').value)
        freshness_sec = float(self.get_parameter('odom_freshness_sec').value)
        start_ns = self.get_clock().now().nanoseconds
        stable_since_ns = None

        while rclpy.ok() and not self.cancel_requested:
            now_ns = self.get_clock().now().nanoseconds
            if (now_ns - start_ns) / 1e9 > timeout_sec:
                return False, 'base did not become stationary before timeout'

            odom = self.latest_local_odom
            rx_age = (now_ns - self.latest_local_odom_rx_ns) / 1e9 if self.latest_local_odom_rx_ns else float('inf')
            if odom is None or rx_age > freshness_sec:
                stable_since_ns = None
                await asyncio.sleep(0.05)
                continue

            pose_age = (
                (now_ns - self.latest_pose_motion_rx_ns) / 1e9
                if self.latest_pose_motion_rx_ns else float('inf')
            )
            if (
                self.latest_pose_linear_mps is None
                or self.latest_pose_angular_rps is None
                or pose_age > freshness_sec
            ):
                # Do not fall back to twist-only stationary detection. Batch-LIO
                # may publish zero twist even while its pose is changing.
                stable_since_ns = None
                await asyncio.sleep(0.05)
                continue

            t = odom.twist.twist
            linear = math.sqrt(t.linear.x * t.linear.x + t.linear.y * t.linear.y + t.linear.z * t.linear.z)
            angular = math.sqrt(t.angular.x * t.angular.x + t.angular.y * t.angular.y + t.angular.z * t.angular.z)
            pose_linear = float(self.latest_pose_linear_mps)
            pose_angular = float(self.latest_pose_angular_rps)
            stationary = (
                linear <= linear_limit
                and angular <= angular_limit
                and pose_linear <= pose_linear_limit
                and pose_angular <= pose_angular_limit
            )
            if stationary:
                if stable_since_ns is None:
                    stable_since_ns = now_ns
                elif (now_ns - stable_since_ns) / 1e9 >= hold_sec:
                    return True, (
                        f'stationary twist={linear:.3f}m/s,{angular:.3f}rad/s '
                        f'pose_delta={pose_linear:.3f}m/s,{pose_angular:.3f}rad/s'
                    )
            else:
                stable_since_ns = None
            await asyncio.sleep(0.05)
        return False, 'stationary check canceled'

    async def execute_mission(self, goal_handle):
        self.active_goal_handle = goal_handle
        self.cancel_requested = False
        result = ExecuteInspectionMission.Result()
        completed = 0
        if self.estop_latched:
            goal_handle.abort()
            result.success, result.mission_id = False, ''
            result.completed_points, result.error_code = 0, 500
            result.message = 'emergency stop latched'
            return result
        try:
            mission = load_mission(goal_handle.request.mission_file)
            writer = RecordWriter(self.record_root, mission)
            self.pending_hmi_mission = mission.source_file
            for index, point in enumerate(mission.points):
                await self.wait_while_paused(goal_handle, mission, point, index)
                if self.cancel_requested or goal_handle.is_cancel_requested:
                    return self.finish_canceled(goal_handle, result, mission.mission_id, completed)

                if not await self.wait_for_localization(goal_handle, mission, point, index):
                    if self.cancel_requested or goal_handle.is_cancel_requested:
                        return self.finish_canceled(goal_handle, result, mission.mission_id, completed)
                    goal_handle.abort()
                    result.success, result.mission_id = False, mission.mission_id
                    result.completed_points, result.error_code, result.message = (
                        completed, 1200,
                        'localization hold timed out before navigation')
                    return result

                self.publish_status(MissionStatus.NAVIGATING, mission.mission_id, point.id, index,
                                    len(mission.points), 'sending Nav2 goal', goal_handle=goal_handle)
                nav_ok, nav_error, localization_lost = await self.navigate(goal_handle, point)
                resume_limit = max(0, int(self.get_parameter('localization_resume_limit').value))
                resumes = 0
                if localization_lost and not (self.cancel_requested or goal_handle.is_cancel_requested):
                    self.publish_status(MissionStatus.PAUSED, mission.mission_id, point.id, index,
                                        len(mission.points),
                                        'nav goal cancelled by localization hold', goal_handle=goal_handle)
                while (localization_lost and resumes < resume_limit and rclpy.ok()
                       and not self.cancel_requested and not goal_handle.is_cancel_requested):
                    if not await self.wait_for_localization(goal_handle, mission, point, index):
                        break
                    resumes += 1
                    self.publish_status(MissionStatus.NAVIGATING, mission.mission_id, point.id, index,
                                        len(mission.points),
                                        f'resuming after localization recovery ({resumes}/{resume_limit})',
                                        goal_handle=goal_handle)
                    nav_ok, nav_error, localization_lost = await self.navigate(goal_handle, point)
                if self.cancel_requested or goal_handle.is_cancel_requested:
                    return self.finish_canceled(goal_handle, result, mission.mission_id, completed)
                if localization_lost:
                    goal_handle.abort()
                    result.success, result.mission_id = False, mission.mission_id
                    result.completed_points, result.error_code, result.message = (
                        completed, 1200,
                        'localization lost during navigation and did not recover within the hold window')
                    return result
                if not nav_ok:
                    goal_handle.abort()
                    result.success, result.mission_id = False, mission.mission_id
                    result.completed_points, result.error_code, result.message = completed, 1000, nav_error
                    return result

                if point.transit:
                    # Transit waypoint: navigate only, no stationary hold,
                    # settle, tool or views.
                    self.publish_status(MissionStatus.NAVIGATING, mission.mission_id, point.id, index,
                                        len(mission.points), 'transit waypoint passed', goal_handle=goal_handle)
                    completed += 1
                    continue

                if not await self.wait_for_localization(goal_handle, mission, point, index):
                    if self.cancel_requested or goal_handle.is_cancel_requested:
                        return self.finish_canceled(goal_handle, result, mission.mission_id, completed)
                    goal_handle.abort()
                    result.success, result.mission_id = False, mission.mission_id
                    result.completed_points, result.error_code, result.message = (
                        completed, 1200,
                        'localization hold timed out before camera capture')
                    return result

                self.publish_status(MissionStatus.STABILIZING, mission.mission_id, point.id, index,
                                    len(mission.points), 'waiting for measured base stop', goal_handle=goal_handle)
                stopped, stop_detail = await self.wait_until_stationary()
                if not stopped:
                    goal_handle.abort()
                    result.success, result.mission_id = False, mission.mission_id
                    result.completed_points, result.error_code, result.message = completed, 1100, stop_detail
                    return result

                settle = point.settle_time if point.settle_time >= 0 else float(self.get_parameter('default_point_settle_sec').value)
                if settle > 0:
                    self.publish_status(MissionStatus.STABILIZING, mission.mission_id, point.id, index,
                                        len(mission.points), f'{stop_detail}; extra settle {settle:.2f}s', goal_handle=goal_handle)
                    await asyncio.sleep(settle)

                if point.tool is not None:
                    self.publish_status(MissionStatus.TOOLING, mission.mission_id, point.id, index,
                                        len(mission.points), f'tool {point.tool.name}', goal_handle=goal_handle)
                    tool_result = await self.execute_tool(point)
                    writer.append(self.make_tool_record(mission, point, tool_result))
                    if not tool_result['success'] and point.tool.required:
                        goal_handle.abort()
                        result.success, result.mission_id = False, mission.mission_id
                        result.completed_points = completed
                        result.error_code = int(tool_result.get('error_code', 1300))
                        result.message = f'required tool {point.tool.name} failed: {tool_result["message"]}'
                        return result

                for view in point.views:
                    await self.wait_while_paused(goal_handle, mission, point, index)
                    if self.cancel_requested or goal_handle.is_cancel_requested:
                        return self.finish_canceled(goal_handle, result, mission.mission_id, completed)
                    self.publish_status(MissionStatus.CAPTURING, mission.mission_id, point.id, index,
                                        len(mission.points), view.tag, goal_handle=goal_handle)
                    capture = await self.capture(view)
                    if not capture['success'] and view.required:
                        goal_handle.abort()
                        result.success, result.mission_id = False, mission.mission_id
                        result.completed_points = completed
                        result.error_code = int(capture['error_code'])
                        result.message = f'required view {view.tag} failed: {capture["message"]}'
                        return result
                    capture['image_path'] = writer.adopt_image(capture.get('image_path', ''), point.id, view.tag)
                    writer.append(self.make_record(mission, point, view, capture))
                completed += 1

            goal_handle.succeed()
            result.success, result.mission_id = True, mission.mission_id
            result.completed_points, result.error_code, result.message = completed, 0, str(writer.directory)
            self.publish_status(MissionStatus.COMPLETED, mission.mission_id, '', completed,
                                len(mission.points), str(writer.directory), goal_handle=goal_handle)
            return result
        except Exception as exc:
            self.get_logger().error(f'mission failed: {exc!r}')
            if goal_handle.is_active:
                goal_handle.abort()
            result.success, result.completed_points, result.error_code, result.message = False, completed, 900, str(exc)
            return result
        finally:
            self.active_nav_goal = None
            self.active_camera_goal = None
            self.active_goal_handle = None

    def finish_canceled(self, goal_handle, result, mission_id, completed):
        goal_handle.canceled()
        result.success, result.mission_id = False, mission_id
        if self.estop_latched:
            result.completed_points, result.error_code, result.message = completed, 500, 'emergency stop latched'
        else:
            result.completed_points, result.error_code, result.message = completed, 400, 'mission canceled'
        return result

    async def navigate(self, goal_handle, point):
        timeout = float(self.get_parameter('nav_server_timeout_sec').value)
        if not self.nav_client.wait_for_server(timeout_sec=timeout):
            return False, 'Nav2 NavigateToPose action unavailable', False
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = self.get_clock().now().to_msg(), point.frame_id
        pose.pose.position.x, pose.pose.position.y = point.x, point.y
        qx, qy, qz, qw = yaw_to_quaternion(point.yaw)
        pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
        pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
        goal = NavigateToPose.Goal()
        goal.pose = pose
        self.active_nav_goal = await self.nav_client.send_goal_async(goal)
        if not self.active_nav_goal.accepted:
            self.active_nav_goal = None
            return False, 'Nav2 goal rejected', False

        result_future = self.active_nav_goal.get_result_async()
        done = {'flag': False}

        def _mark_done(_future):
            done['flag'] = True

        result_future.add_done_callback(_mark_done)
        grace = float(self.get_parameter('localization_hold_grace_sec').value)
        unhealthy_since_ns = None
        while not done['flag']:
            await asyncio.sleep(0.2)
            if self.cancel_requested or goal_handle.is_cancel_requested:
                self.active_nav_goal.cancel_goal_async()
                break
            if self.localization_gate_ok():
                unhealthy_since_ns = None
                continue
            now_ns = self.get_clock().now().nanoseconds
            if unhealthy_since_ns is None:
                unhealthy_since_ns = now_ns
            elif (now_ns - unhealthy_since_ns) / 1e9 >= grace:
                self.get_logger().warning(
                    'localization left LOCALIZED during navigation; cancelling Nav2 goal')
                self.active_nav_goal.cancel_goal_async()
                self.active_nav_goal = None
                return False, 'localization lost during navigation', True

        wrapped = await result_future
        self.active_nav_goal = None
        ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED
        return ok, f'Nav2 finished with status={wrapped.status}', False

    async def capture(self, view):
        timeout = float(self.get_parameter('camera_server_timeout_sec').value)
        if not self.camera_client.wait_for_server(timeout_sec=timeout):
            return {'success': False, 'error_code': 200, 'message': 'AcquireView unavailable'}
        goal = AcquireView.Goal()
        goal.heading, goal.roll, goal.pitch = view.heading, view.roll, view.pitch
        goal.capture_name, goal.tag = view.tag, view.tag
        goal.tolerance, goal.timeout = view.tolerance, view.timeout
        goal.stable_samples = view.stable_samples
        goal.settle_time, goal.image_timeout = view.settle_time, view.image_timeout
        goal.save_image = view.save_image
        self.active_camera_goal = await self.camera_client.send_goal_async(goal)
        if not self.active_camera_goal.accepted:
            self.active_camera_goal = None
            return {'success': False, 'error_code': 201, 'message': 'AcquireView rejected'}
        wrapped = await self.active_camera_goal.get_result_async()
        self.active_camera_goal = None
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or wrapped.result is None:
            return {
                'success': False,
                'error_code': 202,
                'message': f'AcquireView action finished with status={wrapped.status}',
            }
        r = wrapped.result
        return {
            'success': bool(r.success), 'error_code': int(r.error_code), 'message': r.message,
            'image_path': r.image_path, 'image_stamp': r.image_stamp,
            'gimbal_heading': float(r.actual_heading), 'gimbal_roll': float(r.actual_roll),
            'gimbal_pitch': float(r.actual_pitch),
        }

    async def execute_tool(self, point):
        timeout = float(self.get_parameter('tool_server_timeout_sec').value)
        if not self.tool_client.wait_for_server(timeout_sec=timeout):
            return {'success': False, 'error_code': 1301, 'message': 'ExecuteTool action unavailable'}
        goal = ExecuteTool.Goal()
        goal.tool = point.tool.name
        goal.point_id = point.id
        goal.params_yaml = point.tool.params_yaml
        self.active_tool_goal = await self.tool_client.send_goal_async(goal)
        if not self.active_tool_goal.accepted:
            self.active_tool_goal = None
            return {'success': False, 'error_code': 1302, 'message': 'ExecuteTool goal rejected'}
        wrapped = await self.active_tool_goal.get_result_async()
        self.active_tool_goal = None
        if wrapped.result is None:
            return {'success': False, 'error_code': 1300, 'message': 'ExecuteTool returned no result'}
        r = wrapped.result
        return {'success': bool(r.success), 'error_code': int(r.error_code), 'message': str(r.message)}

    def make_tool_record(self, mission, point, tool_result):
        return {
            'mission_id': mission.mission_id, 'map_id': mission.map_id,
            'point_id': point.id, 'view_tag': f'tool:{point.tool.name}',
            'tool_success': bool(tool_result.get('success')),
            'tool_error_code': int(tool_result.get('error_code', 0)),
            'tool_message': str(tool_result.get('message', '')),
            'image_path': '',
        }

    def nearest_rtk(self, stamp_ns):
        if not self.rtk_samples:
            return None, None
        sample_ns, msg = min(self.rtk_samples, key=lambda s: abs(s[0] - stamp_ns))
        age_sec = abs(sample_ns - stamp_ns) / 1e9
        if age_sec > float(self.get_parameter('rtk_max_age_sec').value):
            return None, age_sec
        return msg, age_sec

    def pose_at(self, stamp):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.global_frame, self.base_frame, Time.from_msg(stamp),
                timeout=Duration(seconds=float(self.get_parameter('tf_lookup_timeout_sec').value)))
            return tf.transform
        except TransformException as exc:
            self.get_logger().warning(f'pose lookup failed at image time: {exc}')
            return None

    def make_record(self, mission, point, view, capture):
        stamp = capture.get('image_stamp')
        stamp_ns = Time.from_msg(stamp).nanoseconds if stamp is not None else self.get_clock().now().nanoseconds
        pose = self.pose_at(stamp) if stamp is not None else None
        rtk, rtk_age = self.nearest_rtk(stamp_ns)
        return {
            'mission_id': mission.mission_id, 'map_id': mission.map_id, 'point_id': point.id,
            'view_tag': view.tag, 'image_path': capture.get('image_path', ''),
            'image_sec': int(stamp.sec) if stamp else 0, 'image_nanosec': int(stamp.nanosec) if stamp else 0,
            'pose_valid': pose is not None,
            'x': pose.translation.x if pose else None, 'y': pose.translation.y if pose else None,
            'z': pose.translation.z if pose else None,
            'qx': pose.rotation.x if pose else None, 'qy': pose.rotation.y if pose else None,
            'qz': pose.rotation.z if pose else None, 'qw': pose.rotation.w if pose else None,
            'rtk_valid': rtk is not None and int(rtk.status.status) >= 0,
            'rtk_age_sec': rtk_age,
            'latitude': rtk.latitude if rtk else None, 'longitude': rtk.longitude if rtk else None,
            'altitude': rtk.altitude if rtk else None, 'navsat_status': int(rtk.status.status) if rtk else -99,
            'gimbal_heading': capture.get('gimbal_heading'), 'gimbal_roll': capture.get('gimbal_roll'),
            'gimbal_pitch': capture.get('gimbal_pitch'), 'camera_error_code': int(capture.get('error_code', 0)),
        }


def main(args=None):
    rclpy.init(args=args)
    node = MissionRuntime()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
