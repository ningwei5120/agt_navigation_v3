"""ROS2-level simulated AGT robot for the fleet platform.

Implements the SAME interfaces as a physical agt_navigation_v3 robot so the
platform connects through rosbridge exactly like with a real machine:

  publishes  /agt/fleet/telemetry   (FleetTelemetry, ~2 Hz)
  publishes  /agt/mission/status    (MissionStatus on state changes)
  publishes  /agt/e_stop/state      (Bool, transient_local latched)
  services   /agt/mission/load                (LoadMission)
             /agt/mission/get_state           (Trigger -> JSON in message)
             /agt/task/pause                  (SetBool: true=pause/false=resume)
             /agt/task/cancel                 (Trigger)
             /agt/e_stop, /agt/e_stop/reset   (Trigger, latched)
             /agt/localization/relocalize     (Trigger)
  action     /agt/mission/execute   (ExecuteInspectionMission)

One instance per ROS_DOMAIN_ID with its own rosbridge port; see
launch/fleet_robot.launch.py.
"""
from __future__ import annotations

import json
import math
import re
import threading
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from agt_robot_interfaces.action import ExecuteInspectionMission
from agt_robot_interfaces.msg import FleetTelemetry, MissionStatus
from agt_robot_interfaces.srv import LoadMission
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

SPEED_MPS = 4.0
STEP_SEC = 0.1
TOOL_SEC = 1.5
CAPTURE_SEC = 0.4
SETTLE_CAP_SEC = 20.0


class SimRobot(Node):
    def __init__(self) -> None:
        super().__init__('agt_fleet_sim_robot')
        defaults = {
            'robot_id': 'sim-01',
            'robot_name': '',
            'category': 'inspection',
            'spawn_x': 10.0,
            'spawn_y': 10.0,
            'spawn_yaw': 0.0,
            'map_id': 'site_a',
            'map_version': 'v1',
            'telemetry_rate_hz': 2.0,
            'sim_mission_dir': '',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.robot_id = str(self.get_parameter('robot_id').value)
        self.robot_name = str(self.get_parameter('robot_name').value) or self.robot_id
        self.category = str(self.get_parameter('category').value)
        self.x = float(self.get_parameter('spawn_x').value)
        self.y = float(self.get_parameter('spawn_y').value)
        self.yaw = float(self.get_parameter('spawn_yaw').value)
        self.battery = 96.0
        self.loc_state = 3  # LOCALIZED
        self.estop_latched = False
        self.paused = False
        self.cancel_requested = False
        self.busy = False
        self.pending_mission_file = ''
        self.mission = {
            # 255 = no mission (FleetTelemetry convention; MissionStatus.msg has no NONE constant)
            'state': 255,
            'mission_id': '',
            'point_index': 0,
            'point_count': 0,
            'error_code': 0,
            'detail': '',
        }
        self.extras: dict = {}
        if self.category == 'plant_protection':
            self.extras = {'tank_percent': 88.0}
        elif self.category == 'transport':
            self.extras = {'loaded': False}

        mission_dir = str(self.get_parameter('sim_mission_dir').value).strip()
        self.mission_dir = Path(mission_dir).expanduser() if mission_dir else Path.home() / '.ros' / 'agt_fleet_sim_missions'
        self.mission_dir.mkdir(parents=True, exist_ok=True)

        group = ReentrantCallbackGroup()
        self.telemetry_pub = self.create_publisher(FleetTelemetry, '/agt/fleet/telemetry', 10)
        self.status_pub = self.create_publisher(MissionStatus, '/agt/mission/status', 10)
        latched = QoSProfile(depth=1)
        latched.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.estop_pub = self.create_publisher(Bool, '/agt/e_stop/state', latched)
        self._publish_estop()

        self.create_service(LoadMission, '/agt/mission/load', self.on_load_mission, callback_group=group)
        self.create_service(Trigger, '/agt/mission/get_state', self.on_get_state, callback_group=group)
        self.create_service(Trigger, '/agt/task/start', self.on_start, callback_group=group)
        self.create_service(SetBool, '/agt/task/pause', self.on_pause, callback_group=group)
        self.create_service(Trigger, '/agt/task/cancel', self.on_cancel, callback_group=group)
        self.create_service(Trigger, '/agt/e_stop', self.on_estop, callback_group=group)
        self.create_service(Trigger, '/agt/e_stop/reset', self.on_estop_reset, callback_group=group)
        self.create_service(Trigger, '/agt/localization/relocalize', self.on_relocalize, callback_group=group)

        self.action_server = ActionServer(
            self,
            ExecuteInspectionMission,
            '/agt/mission/execute',
            execute_callback=self.execute_mission,
            goal_callback=self.on_goal,
            cancel_callback=lambda _h: CancelResponse.ACCEPT,
            callback_group=group,
        )

        rate = max(float(self.get_parameter('telemetry_rate_hz').value), 0.5)
        self.create_timer(1.0 / rate, self.publish_telemetry)
        self.get_logger().info(
            f'agt_fleet_sim robot {self.robot_id!r} ({self.category}) up at '
            f'({self.x:.1f}, {self.y:.1f}); mission dir: {self.mission_dir}')

    # ---------- helpers ----------
    def _publish_estop(self) -> None:
        msg = Bool()
        msg.data = self.estop_latched
        self.estop_pub.publish(msg)

    def _set_mission(self, state: int, detail: str = '', error_code: int = 0) -> None:
        self.mission['state'] = int(state)
        self.mission['detail'] = detail
        if error_code:
            self.mission['error_code'] = int(error_code)
        msg = MissionStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.state = int(state)
        msg.mission_id = self.mission['mission_id']
        msg.point_index = int(self.mission['point_index'])
        msg.point_count = int(self.mission['point_count'])
        msg.detail = detail
        msg.error_code = int(self.mission['error_code'])
        self.status_pub.publish(msg)

    def _sleep(self, seconds: float, goal_handle=None) -> str:
        """Sleep with pause/cancel/e-stop awareness. Returns '' or abort reason."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            reason = self._check_abort(goal_handle)
            if reason:
                return reason
            while self.paused:
                time.sleep(STEP_SEC)
                reason = self._check_abort(goal_handle)
                if reason:
                    return reason
            time.sleep(min(STEP_SEC, max(0.0, end - time.monotonic())))
        return ''

    def _check_abort(self, goal_handle=None) -> str:
        if self.estop_latched:
            return 'estop'
        if self.cancel_requested or (goal_handle is not None and goal_handle.is_cancel_requested):
            return 'cancel'
        return ''

    # ---------- services ----------
    def on_load_mission(self, request, response):
        name = str(request.file_name).strip()
        if not re.fullmatch(r'[A-Za-z0-9._-]{1,128}', name) or not name.endswith(('.yaml', '.yml')):
            response.success = False
            response.message = 'invalid file_name'
            return response
        try:
            target = (self.mission_dir / name).resolve()
            if target.parent != self.mission_dir.resolve():
                raise ValueError('path escape')
            tmp = target.with_name(target.name + '.tmp')
            tmp.write_text(request.mission_yaml, encoding='utf-8')
            doc = yaml.safe_load(tmp.read_text(encoding='utf-8')) or {}
            if not doc.get('points'):
                raise ValueError('mission yaml has no points')
            tmp.replace(target)
            self.pending_mission_file = str(target)
            response.success = True
            response.mission_file = str(target)
            response.message = f"mission {doc.get('mission_id', '')!r} validated"
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = f'load failed: {exc}'
        return response

    def on_get_state(self, _request, response):
        response.success = True
        response.message = json.dumps(self.mission, ensure_ascii=False)
        return response

    def on_pause(self, request, response):
        self.paused = bool(request.data)
        if self.busy:
            if self.paused:
                self._set_mission(MissionStatus.PAUSED, 'paused by operator')
            elif self.mission['state'] == int(MissionStatus.PAUSED):
                self._set_mission(MissionStatus.NAVIGATING, 'resumed')
        response.success = True
        response.message = 'paused' if self.paused else 'resumed'
        return response

    def on_cancel(self, _request, response):
        self.cancel_requested = True
        response.success = True
        response.message = 'cancel requested'
        return response

    def on_estop(self, _request, response):
        self.estop_latched = True
        self.paused = False
        self.cancel_requested = True
        self._publish_estop()
        self._set_mission(MissionStatus.ERROR, 'emergency stop latched', 500)
        self.get_logger().error('EMERGENCY STOP latched')
        response.success = True
        response.message = 'emergency stop latched'
        return response

    def on_estop_reset(self, _request, response):
        self.estop_latched = False
        self.cancel_requested = False
        self._publish_estop()
        self.get_logger().info('emergency stop released')
        response.success = True
        response.message = 'released'
        return response

    def on_relocalize(self, _request, response):
        self.loc_state = 6  # RELOCALIZING

        def _finish():
            time.sleep(2.0)
            self.loc_state = 3

        threading.Thread(target=_finish, daemon=True).start()
        response.success = True
        response.message = 'relocalization started'
        return response

    # ---------- action ----------
    def on_goal(self, _goal):
        if self.estop_latched or self.busy:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_start(self, _request, response):
        """HMI-compatible start channel (mirrors agt_navigation_runtime):
        run the mission previously uploaded via /agt/mission/load."""
        if not self.pending_mission_file:
            response.success, response.message = False, 'no mission loaded'
            return response
        if self.busy:
            response.success, response.message = False, 'a mission is already active'
            return response
        path = self.pending_mission_file
        threading.Thread(target=self._run_mission, args=(path, None), daemon=True).start()
        response.success, response.message = True, 'mission started'
        return response

    def execute_mission(self, goal_handle):
        return self._run_mission(goal_handle.request.mission_file, goal_handle)

    def _run_mission(self, mission_path, goal_handle):
        result = ExecuteInspectionMission.Result()
        if self.busy:
            if goal_handle is not None:
                goal_handle.abort()
            result.success, result.error_code, result.message = False, 900, 'a mission is already active'
            return result
        self.busy = True
        self.cancel_requested = False
        completed = 0
        try:
            doc = yaml.safe_load(Path(mission_path).read_text(encoding='utf-8')) or {}
            points = doc.get('points') or []
            self.mission.update({
                'mission_id': str(doc.get('mission_id', '')),
                'point_index': 0,
                'point_count': len(points),
                'error_code': 0,
            })
            for index, p in enumerate(points):
                self.mission['point_index'] = index
                reason = self._check_abort(goal_handle)
                if reason:
                    return self._abort(goal_handle, result, completed, reason)
                self._set_mission(MissionStatus.NAVIGATING, 'navigating')
                reason = self._navigate_to(goal_handle, p)
                if reason:
                    return self._abort(goal_handle, result, completed, reason)
                if bool(p.get('transit', False)):
                    completed += 1
                    continue
                self._set_mission(MissionStatus.STABILIZING, 'settling')
                settle = min(max(float(p.get('settle_time', 1.0)), 0.0), SETTLE_CAP_SEC)
                reason = self._sleep(settle, goal_handle)
                if reason:
                    return self._abort(goal_handle, result, completed, reason)
                if isinstance(p.get('tool'), dict):
                    self._set_mission(MissionStatus.TOOLING, f"tool {p['tool'].get('name', '')}")
                    reason = self._sleep(TOOL_SEC, goal_handle)
                    if reason:
                        return self._abort(goal_handle, result, completed, reason)
                if p.get('views'):
                    self._set_mission(MissionStatus.CAPTURING, 'capturing')
                    reason = self._sleep(CAPTURE_SEC, goal_handle)
                    if reason:
                        return self._abort(goal_handle, result, completed, reason)
                completed += 1
            self.mission['point_index'] = self.mission['point_count']
            self._set_mission(MissionStatus.COMPLETED, 'completed')
            if goal_handle is not None:
                goal_handle.succeed()
            result.success = True
            result.mission_id = self.mission['mission_id']
            result.completed_points = completed
            result.message = 'sim mission completed'
            return result
        except Exception as exc:  # noqa: BLE001
            if goal_handle is not None:
                goal_handle.abort()
            result.success = False
            result.error_code = 900
            result.completed_points = completed
            result.message = str(exc)
            return result
        finally:
            self.busy = False
            self.cancel_requested = False

    def _abort(self, goal_handle, result, completed: int, reason: str):
        if reason == 'estop':
            goal_handle.abort()
            self._set_mission(MissionStatus.ERROR, 'emergency stop latched', 500)
            result.success = False
            result.error_code = 500
            result.completed_points = completed
            result.message = 'emergency stop latched'
        else:
            goal_handle.canceled()
            self._set_mission(MissionStatus.CANCELED, 'canceled', 400)
            result.success = False
            result.error_code = 400
            result.completed_points = completed
            result.message = 'mission canceled'
        return result

    def _navigate_to(self, goal_handle, p) -> str:
        try:
            target = p.get('pose') or {}
            tx = float(target.get('x', self.x))
            ty = float(target.get('y', self.y))
            tyaw = float(target.get('yaw', 0.0))
        except (TypeError, ValueError):
            return ''  # malformed point: skip movement
        step = SPEED_MPS * STEP_SEC
        while True:
            reason = self._check_abort(goal_handle)
            if reason:
                return reason
            while self.paused:
                time.sleep(STEP_SEC)
                reason = self._check_abort(goal_handle)
                if reason:
                    return reason
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist <= step:
                self.x, self.y, self.yaw = tx, ty, tyaw
                return ''
            self.yaw = math.atan2(dy, dx)
            self.x += math.cos(self.yaw) * step
            self.y += math.sin(self.yaw) * step
            time.sleep(STEP_SEC)

    # ---------- telemetry ----------
    def publish_telemetry(self) -> None:
        self.battery = max(8.0, self.battery - 0.001)
        msg = FleetTelemetry()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robot_id = self.robot_id
        msg.robot_name = self.robot_name
        msg.localization_state = int(self.loc_state)
        msg.map_id = str(self.get_parameter('map_id').value)
        msg.map_version = str(self.get_parameter('map_version').value)
        msg.x, msg.y, msg.yaw = float(self.x), float(self.y), float(self.yaw)
        msg.linear_speed_mps = 0.0 if (self.paused or self.estop_latched) else (
            SPEED_MPS if self.mission['state'] == int(MissionStatus.NAVIGATING) and self.busy else 0.0)
        msg.angular_speed_rps = 0.0
        msg.battery_percent = round(self.battery, 1)
        msg.battery_voltage = -1.0
        msg.control_mode = 'navigation'
        msg.e_stop_latched = self.estop_latched
        msg.mission_state = int(self.mission['state'])
        msg.mission_id = str(self.mission['mission_id'])
        msg.point_index = int(self.mission['point_index'])
        msg.point_count = int(self.mission['point_count'])
        msg.error_code = int(self.mission['error_code'])
        msg.extras_json = json.dumps(self.extras, ensure_ascii=False)
        self.telemetry_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimRobot()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
