"""robot_control_node (Main Control Node / Action Client)

Role (doc2 #5, doc1 #1):
- Main node that talks with robot_ui_node.
- Sends SERVICE requests to robot_can_node for calibration/activation.
- Sends ACTION goals to ascender_control_node / wheelleg_control_node.
- Receives feedback (remaining distance/position) and result (elapsed time, current position).

Design notes:
- This node is an Action CLIENT (not server). It orchestrates high-level commands.
- Keep UI topic names stable if possible; map them to actions/services here.
- Use callbacks only for light work; heavy sequencing should be state-machine driven.
"""

from __future__ import annotations

import math
import os
import time
import uuid

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient

from std_msgs.msg import String
from unique_identifier_msgs.msg import UUID
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import JointState
from robot_interfaces.srv import RobotCommand
from robot_interfaces.action import MovePosition, MoveLegs
from rcl_interfaces.msg import SetParametersResult

from .WheellegController.wheelleg_pose_sequences import WheellegPoseSequences
from .WheellegController.wheelleg_kinematics import WheellegKinematics


class RobotControlNode(Node, WheellegPoseSequences):
    def __init__(self) -> None:
        super().__init__('robot_control_node')

        # -----------------------------
        # Parameters (spec-aligned)
        # -----------------------------
        self.declare_parameter('urdf_path', '')
        self.declare_parameter('ascender_action_name', '/ascender/move_position')
        self.declare_parameter('wheelleg_action_name', '/wheelleg/move_legs')
        self.declare_parameter('wheelleg_position_action_name', '/wheelleg/move_position')
        self.declare_parameter('sequence_duration', 6.0)
        self.declare_parameter('can_command_service', '/can_node_command')  # spec
        self.declare_parameter('ascender_command_service', '/ascender/control_node_command')
        self.declare_parameter('wheelleg_command_service', '/wheelleg/control_node_command')
        self.declare_parameter('control_command_service', '/robot/control_node_command')

        ascender_action = self.get_parameter('ascender_action_name').value
        wheelleg_action = self.get_parameter('wheelleg_action_name').value
        can_service = self.get_parameter('can_command_service').value
        asc_service = self.get_parameter('ascender_command_service').value
        wleg_service = self.get_parameter('wheelleg_command_service').value
        control_service = self.get_parameter('control_command_service').value

        # -----------------------------
        # Service clients
        # -----------------------------
        self._can_cmd_client = self.create_client(RobotCommand, can_service)
        self._asc_cmd_client = self.create_client(RobotCommand, asc_service)
        self._wleg_cmd_client = self.create_client(RobotCommand, wleg_service)

        # -----------------------------
        # Action clients -> control nodes
        # -----------------------------
        self._ascender_client = ActionClient(self, MovePosition, ascender_action)
        self._wheelleg_client = ActionClient(self, MoveLegs, wheelleg_action)
        self._wheelleg_position_client = ActionClient(
            self, MovePosition, self.get_parameter('wheelleg_position_action_name').value)
        self.add_on_set_parameters_callback(self._validate_control_parameters)

        # -----------------------------
        # Spec subscriptions (monitor/control inputs)
        # -----------------------------
        self.create_subscription(JointState, '/ascender/joint_states_desired', self._on_ascender_joint_desired, 1)
        self.create_subscription(JointState, '/wheelleg/joint_states_desired', self._on_joint_desired, 1)
        self.create_subscription(PoseStamped, '/wheelleg/robot_pose', self._on_wheelleg_pose, 1)
        self.create_subscription(PoseStamped, '/ascender/robot_pose', self._on_pose, 1)
        self.create_subscription(PoseStamped, '/ascender/robot_pose_desired', self._on_pose_desired, 1)
        for f in ('LF', 'RF', 'LR', 'RR'):
            self.create_subscription(PointStamped, f'/wheelleg/{f}_leg_pose_desired',
                                     lambda msg, frame=f: self._on_leg_pose_desired(msg, frame), 1)

        self._wheelleg_stop_pub = self.create_publisher(String, '/wheelleg/stop', 10)
        # 모드 이름과 기존 poses.yaml을 사용해 상위 노드에서 시퀀스를 구성한다.
        self._motor_names = [f'wheelleg_q{i+1}' for i in range(12)]
        self._default_leg_positions = [0.0, -180.0, -130.0, 0.0, 180.0, 130.0,
                                       0.0, 180.0, 130.0, 0.0, -180.0, -130.0]
        self._pose_sequences = self._load_pose_sequences()
        self._kinematics = None
        try:
            urdf_path = self.get_parameter('urdf_path').value or os.path.join(
                get_package_share_directory('robot_description'), 'urdf', 'dummy_wheelleg.urdf')
            self._kinematics = WheellegKinematics(urdf_path)
        except (OSError, KeyError, ValueError, LookupError) as exc:
            self.get_logger().warn(f'wheelleg FK unavailable: {exc}')
        self._last_wheelleg_feedback_time = 0.0
        self._wheelleg_generation = 0
        self._wheelleg_goal_handle = None
        self._wheelleg_steps = []
        self._wheelleg_pending_ids = set()
        self._pending_step = None
        self.create_timer(0.05, self._check_wheelleg_step)

        # Legacy/UI command topic kept
        self.create_subscription(String, 'ui/robot_command', self._on_ui_command, 10)

        # Spec service server (UI -> robot_control_node)
        self.create_service(RobotCommand, control_service, self._on_control_node_command)

        # Optional: publisher for UI feedback/status
        self._status_pub = self.create_publisher(String, 'robot_control/status', 10)

        self._mode = 'default'
        self._last_joint_state = None
        self._last_pose = None
        self._last_wheelleg_pose = None
        self._last_pose_desired = None
        self._last_leg_pose_desired = {}

        self.get_logger().info('robot_control_node skeleton started (fill TODOs).')

    def _validate_control_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'sequence_duration':
                if not isinstance(parameter.value, (int, float)) or not math.isfinite(parameter.value) or parameter.value <= 0:
                    return SetParametersResult(successful=False, reason='sequence_duration must be positive')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    # Spec service handling
    # ------------------------------------------------------------------
    def _on_control_node_command(self, request: RobotCommand.Request, response: RobotCommand.Response):
        """Spec: /robot/control_node_command

        - activation/calibration/stop: forward to /can_node_command
        - land/stand/horizontal/vertical: run MoveLegs sequence (placeholder pose targets)
        - mode default/stable: store mode (stable integration TODO)
        """
        cmd = (request.command or '').strip().lower()
        target = (request.target or '').strip().lower()
        enable = bool(request.enable)
        if cmd in ('land', 'stand', 'horizontal', 'vertical', 'default',
                   'forward', 'backward', 'left', 'right', 'stop'):
            if not enable or target not in ('', 'robot', 'wheelleg'):
                response.success = False
                response.message = 'wheelleg command requires enable and a wheelleg target'
                return response
        self.get_logger().info(f'control_node_command: cmd={cmd} target={target} enable={enable}')

        if cmd == 'stop':
            if not enable:
                response.success = True
                response.message = 'stop ignored'
                return response
            self._stop_wheelleg()
            # 기존 robot/ascender STOP의 CAN 서비스 전달은 유지한다.
            ok = True if target == 'wheelleg' else self.send_can_command(
                cmd, target=target or 'robot', enable=enable)
            response.success = bool(ok)
            response.message = 'wheelleg stop requested'
            return response

        if cmd in ('activation', 'activate', 'calibration', 'calibrate'):
            ok = self.send_can_command(cmd, target=target or 'robot', enable=enable)
            response.success = bool(ok)
            response.message = f'forwarded {cmd} to can_node_command ({target or "robot"})'
            return response

        if cmd == 'mode':
            self._mode = target or 'default'
            response.success = True
            response.message = f'mode set to {self._mode} (stable integration TODO)'
            return response

        if cmd in ('land', 'stand', 'horizontal', 'vertical', 'default'):
            if not self.send_wheelleg_goal(cmd, [], float(self.get_parameter('sequence_duration').value)):
                response.success = False
                response.message = 'wheelleg action server unavailable'
                return response
            response.success = True
            response.message = f'수신 완료: {cmd}'
            return response

        if cmd in ('forward', 'backward', 'left', 'right'):
            response.success = self.send_wheelleg_position(cmd)
            response.message = f'수신 요청: {cmd}' if response.success else 'wheelleg action server unavailable'
            return response

        response.success = False
        response.message = f'unknown command: {request.command}'
        return response

    # ------------------------------------------------------------------
    # UI command handling (legacy)
    # ------------------------------------------------------------------
    def _on_ui_command(self, msg: String) -> None:
        """Parse simple UI command and route to service/action (legacy topic)."""
        cmd = msg.data.strip()
        self.get_logger().info(f'Received UI command: {cmd}')
        parts = cmd.split()
        if not parts:
            return
        head = parts[0].lower()
        if head == 'stop':
            self._stop_wheelleg()
            target = parts[1] if len(parts) > 1 else 'robot'
            if target != 'wheelleg':
                self.send_can_command(head, target=target, enable=True)
        elif head in ('calibrate', 'calibration', 'activate', 'activation'):
            target = parts[1] if len(parts) > 1 else 'robot'
            enable = True
            if len(parts) > 2:
                enable = parts[2].lower() in ('1', 'true', 'on', 'yes')
            self.send_can_command(head, target=target, enable=enable)
        elif head == 'move_ascender' and len(parts) >= 5:
            x, y, z, duration = map(float, parts[1:5])
            self.send_ascender_goal(x, y, z, duration)
        elif head == 'move_legs':
            mode = parts[1] if len(parts) > 1 else 'stand'
            try:
                duration = float(parts[2]) if len(parts) > 2 else 2.0
                positions = [float(v) for v in parts[3:]]
                if not math.isfinite(duration) or duration <= 0 or not all(map(math.isfinite, positions)):
                    raise ValueError('invalid duration or positions')
                self.send_wheelleg_goal(mode, positions, duration)
            except ValueError as exc:
                self.get_logger().warn(f'invalid move_legs command: {exc}')
        self._publish_status(f'received: {cmd}')

    # ------------------------------------------------------------------
    # Service call helpers
    # ------------------------------------------------------------------
    def send_can_command(self, command: str, target: str = '', enable: bool = True) -> bool:
        """Send calibration/activation command to robot_can_node (spec: /can_node_command)."""
        if not self._can_cmd_client.service_is_ready():
            self.get_logger().warn('robot_can command service not ready')
            return False

        req = RobotCommand.Request()
        req.command = command
        req.target = target
        req.enable = enable

        future = self._can_cmd_client.call_async(req)
        future.add_done_callback(self._on_can_command_response)
        return True

    # ------------------------------------------------------------------
    # Spec subscription callbacks (monitoring/orchestration inputs)
    # ------------------------------------------------------------------
    def _on_joint_desired(self, msg: JointState) -> None:
        self._last_joint_state = msg

    def _on_ascender_joint_desired(self, msg: JointState) -> None:
        self._last_ascender_joint_desired = msg

    def _on_wheelleg_pose(self, msg: PoseStamped) -> None:
        self._last_wheelleg_pose = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self._last_pose = msg

    def _on_pose_desired(self, msg: PoseStamped) -> None:
        self._last_pose_desired = msg

    def _on_leg_pose_desired(self, msg: PointStamped, frame: str) -> None:
        self._last_leg_pose_desired[frame] = msg

    def _on_can_command_response(self, future) -> None:
        """Handle service response.

        TODO (you fill in):
        - Handle exceptions (service call failed).
        - Publish status to UI.
        """
        try:
            res = future.result()
            self.get_logger().info(f'CAN command result: success={res.success} msg={res.message}')
            self._publish_status(f'can: {res.message}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'CAN command service failed: {exc}')

    # ------------------------------------------------------------------
    # Action helpers (Ascender)
    # ------------------------------------------------------------------
    def send_ascender_goal(self, x: float, y: float, z: float, duration: float) -> None:
        """Send MovePosition goal to ascender_control_node.

        TODO (you fill in):
        - Wait for action server.
        - Fill MovePosition.Goal fields.
        - Send goal with feedback_callback.
        - Store goal handle so you can cancel later (self._ascender_goal_handle).
        """
        if not self._ascender_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('ascender action server not available')
            return

        goal = MovePosition.Goal()
        goal.target_x = float(x)
        goal.target_y = float(y)
        goal.target_z = float(z)
        goal.duration = float(duration)

        send_future = self._ascender_client.send_goal_async(
            goal,
            feedback_callback=self._on_ascender_feedback,
        )
        send_future.add_done_callback(self._on_ascender_goal_response)

    def _on_ascender_goal_response(self, future) -> None:
        """Called when action server accepts/rejects goal.

        TODO (you fill in):
        - Check goal_handle.accepted.
        - If accepted, attach done callback to get_result_async().
        - Save handle for cancel.
        """
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Ascender goal rejected')
            return
        self.get_logger().info('Ascender goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_ascender_result)

    def _on_ascender_feedback(self, feedback_msg) -> None:
        """Feedback from ascender_control_node.

        TODO (you fill in):
        - feedback_msg.feedback.remaining_x/y/z, progress
        - Forward to UI/status topic.
        """
        fb = feedback_msg.feedback
        self._publish_status(
            f'ascender feedback remaining=({fb.remaining_x:.3f},{fb.remaining_y:.3f},{fb.remaining_z:.3f})'
        )

    def _on_ascender_result(self, future) -> None:
        """Result from ascender_control_node.

        TODO (you fill in):
        - result.success, result.elapsed_time, result.current_x/y/z, result.message
        - Report to UI.
        """
        result = future.result().result
        self.get_logger().info(
            f'Ascender result: success={result.success} elapsed={result.elapsed_time:.2f}s '
            f'pos=({result.current_x:.3f},{result.current_y:.3f},{result.current_z:.3f})'
        )

    # ------------------------------------------------------------------
    # Action helpers (Wheelleg)
    # ------------------------------------------------------------------
    def _stop_wheelleg(self) -> None:
        # 늦게 도착한 goal 응답과 다음 시퀀스 단계도 무효화한다.
        self._wheelleg_generation += 1
        self._wheelleg_steps = []
        self._pending_step = None
        # 아직 서버 응답을 받지 못한 goal도 서버에서 무효화할 수 있게 전달한다.
        msg = String()
        msg.data = ' '.join(self._wheelleg_pending_ids)
        self._wheelleg_stop_pub.publish(msg)
        if self._wheelleg_goal_handle is not None:
            self._wheelleg_goal_handle.cancel_goal_async()
            self._wheelleg_goal_handle = None
        self._publish_status('wheelleg stop requested')

    def send_wheelleg_goal(self, mode: str, target_positions: list[float], duration: float) -> bool:
        if mode in ('forward', 'backward', 'left', 'right', 'stop') and not target_positions:
            return self.send_wheelleg_position(mode)
        if (not math.isfinite(duration) or duration <= 0 or
                (target_positions and (len(target_positions) != len(self._motor_names) or
                                       not all(map(math.isfinite, target_positions))))):
            self._publish_status('invalid wheelleg duration or positions')
            return False
        if mode == 'stop':
            self._stop_wheelleg()
            return True
        if not self._wheelleg_client.server_is_ready():
            self.get_logger().warn('wheelleg action server not ready')
            return False
        # 이전 단계의 완료 콜백이 새 시퀀스를 진행시키지 않도록 한다.
        self._wheelleg_generation += 1
        self._pending_step = None
        generation = self._wheelleg_generation
        poses = self._get_pose_sequence(mode) if not target_positions else []
        if poses:
            # 전체 다리 시퀀스 시간을 단계 수에 나눈다.
            step_duration = duration / len(poses)
            self._wheelleg_steps = [(list(pose), step_duration) for pose in poses]
        else:
            self._wheelleg_steps = [(list(target_positions), duration)]
        self._send_wheelleg_step(mode, generation)
        return True

    def send_wheelleg_position(self, mode: str) -> bool:
        directions = {
            'forward': (1.0, 0.0, 0.0), 'backward': (-1.0, 0.0, 0.0),
            'left': (0.0, -1.0, 0.0), 'right': (0.0, 1.0, 0.0),
        }
        if mode == 'stop':
            self._stop_wheelleg()
            return True
        if mode not in directions or not self._wheelleg_position_client.server_is_ready():
            self.get_logger().warn('wheelleg position action unavailable or invalid direction')
            return False
        self._wheelleg_generation += 1
        generation = self._wheelleg_generation
        self._wheelleg_steps = []
        self._pending_step = None
        goal = MovePosition.Goal()
        goal.target_x, goal.target_y, goal.target_z = directions[mode]
        goal.duration = 0.0  # Wheelleg 방향 이동에는 시간 제한을 적용하지 않는다.
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        goal_key = bytes(goal_id.uuid).hex()
        self._wheelleg_pending_ids.add(goal_key)
        try:
            future = self._wheelleg_position_client.send_goal_async(
                goal, feedback_callback=self._on_wheelleg_feedback, goal_uuid=goal_id)
        except Exception as exc:  # noqa: BLE001
            self._wheelleg_pending_ids.discard(goal_key)
            self._publish_status(f'wheelleg position send failed: {exc}')
            return False
        future.add_done_callback(
            lambda f: self._on_wheelleg_goal_response(f, mode, generation, goal_key))
        return True

    def _send_wheelleg_step(self, mode: str, generation: int) -> None:
        if generation != self._wheelleg_generation or not self._wheelleg_steps:
            return
        positions, duration = self._wheelleg_steps[0]
        goal = MoveLegs.Goal()
        goal.mode = mode
        goal.target_positions = positions
        goal.duration = float(duration)
        goal_id = UUID(uuid=list(uuid.uuid4().bytes))
        goal_key = bytes(goal_id.uuid).hex()
        self._wheelleg_pending_ids.add(goal_key)
        try:
            future = self._wheelleg_client.send_goal_async(
                goal, feedback_callback=self._on_wheelleg_feedback, goal_uuid=goal_id)
        except Exception as exc:  # noqa: BLE001
            self._wheelleg_pending_ids.discard(goal_key)
            self._wheelleg_steps = []
            self._publish_status(f'wheelleg send failed: {exc}')
            return
        future.add_done_callback(
            lambda f: self._on_wheelleg_goal_response(f, mode, generation, goal_key))

    def _on_wheelleg_goal_response(self, future, mode: str, generation: int, goal_key: str) -> None:
        self._wheelleg_pending_ids.discard(goal_key)
        try:
            handle = future.result()
            if not handle.accepted:
                if generation == self._wheelleg_generation:
                    self._wheelleg_steps = []
                    self._publish_status('wheelleg goal rejected')
                return
            if generation != self._wheelleg_generation:
                handle.cancel_goal_async()
                return
            self._wheelleg_goal_handle = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda f: self._on_wheelleg_result(f, mode, generation))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'wheelleg goal response failed: {exc}')
            if generation == self._wheelleg_generation:
                self._wheelleg_steps = []

    def _on_wheelleg_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        now = time.monotonic()
        if now - self._last_wheelleg_feedback_time >= 0.2 or fb.progress >= 1.0:
            self._last_wheelleg_feedback_time = now
            self._publish_status(f'wheelleg progress={fb.progress:.2f}')

    def _on_wheelleg_result(self, future, mode: str, generation: int) -> None:
        if generation != self._wheelleg_generation:
            return
        self._wheelleg_goal_handle = None
        try:
            result = future.result().result
        except Exception as exc:  # noqa: BLE001
            self._wheelleg_steps = []
            self._publish_status(f'wheelleg result failed: {exc}')
            return
        if not result.success:
            self._wheelleg_steps = []
            self._publish_status(f'wheelleg failed: {result.message}')
            return
        if self._wheelleg_steps and self._wheelleg_steps[0][0]:
            # 액션은 목표 발행 완료를 뜻한다. 실제 관절 도달은 CAN 상태로 확인한다.
            self._pending_step = (mode, generation, time.monotonic() + 1.0)
        else:
            self._finish_wheelleg_step(mode, generation)

    def _check_wheelleg_step(self) -> None:
        if self._pending_step is None:
            return
        mode, generation, deadline = self._pending_step
        if generation != self._wheelleg_generation:
            self._pending_step = None
            return
        target = self._wheelleg_steps[0][0]
        msg = self._last_joint_state
        values = dict(zip(msg.name, msg.position)) if msg is not None else {}
        joints_match = all(name in values and abs(values[name] - value) < 1e-3
                           for name, value in zip(self._motor_names, target))
        feet_match = True
        if self._kinematics is not None:
            for frame, xyz in self._kinematics.wheel_centers(target).items():
                point = self._last_leg_pose_desired.get(frame)
                if (point is None or point.header.frame_id != 'base_link' or
                        not math.dist((point.point.x, point.point.y, point.point.z), xyz) < 1e-4):
                    feet_match = False
                    break
        if joints_match and feet_match:
            self._pending_step = None
            self._finish_wheelleg_step(mode, generation)
        elif time.monotonic() >= deadline:
            self._stop_wheelleg()
            self._publish_status('wheelleg desired state timeout')

    def _finish_wheelleg_step(self, mode: str, generation: int) -> None:
        if generation != self._wheelleg_generation:
            return
        if self._wheelleg_steps:
            self._wheelleg_steps.pop(0)
        if self._wheelleg_steps:
            self._send_wheelleg_step(mode, generation)
        else:
            self._publish_status(f'wheelleg complete: {mode}')

    # ------------------------------------------------------------------
    # Utility
    # ------------------------------------------------------------------
    def _publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
