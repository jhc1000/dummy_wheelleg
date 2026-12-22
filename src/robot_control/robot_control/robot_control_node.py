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

import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PointStamped
from sensor_msgs.msg import JointState
from robot_interfaces.srv import RobotCommand
from robot_interfaces.action import MovePosition, MoveLegs


class RobotControlNode(Node):
    def __init__(self) -> None:
        super().__init__('robot_control_node')

        # -----------------------------
        # Parameters (spec-aligned)
        # -----------------------------
        self.declare_parameter('ascender_action_name', '/ascender/move_position')
        self.declare_parameter('wheelleg_action_name', '/wheelleg/move_legs')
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

        # -----------------------------
        # Spec subscriptions (monitor/control inputs)
        # -----------------------------
        self.create_subscription(JointState, '/ascender/joint_states_desired', self._on_joint_desired, 10)
        self.create_subscription(JointState, '/ascender/joint_states_can', self._on_joint_can, 10)
        self.create_subscription(JointState, '/wheelleg/joint_states_desired', self._on_joint_desired, 10)
        self.create_subscription(JointState, '/wheelleg/joint_states_can', self._on_joint_can, 10)
        self.create_subscription(PoseStamped, '/ascender/robot_pose', self._on_pose, 10)
        self.create_subscription(PoseStamped, '/ascender/robot_pose_desired', self._on_pose, 10)
        for f in ('LF', 'RF', 'LR', 'RR'):
            self.create_subscription(PointStamped, f'/wheelleg/{f}_leg_pose', self._on_leg_pose, 10)
            self.create_subscription(PointStamped, f'/wheelleg/{f}_leg_pose_desired', self._on_leg_pose, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joint_can, 10)

        # Legacy/UI command topic kept
        self.create_subscription(String, 'ui/robot_command', self._on_ui_command, 10)

        # Spec service server (UI -> robot_control_node)
        self.create_service(RobotCommand, control_service, self._on_control_node_command)

        # Optional: publisher for UI feedback/status
        self._status_pub = self.create_publisher(String, 'robot_control/status', 10)
        # legacy controller compatibility (run_wheelleg_controller_obov listens on this topic)
        self._legacy_stand_cmd_pub = self.create_publisher(String, 'stand_control_command', 10)

        self._mode = 'default'
        self._last_joint_state = None
        self._last_pose = None

        self.get_logger().info('robot_control_node skeleton started (fill TODOs).')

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
        self.get_logger().info(f'control_node_command: cmd={cmd} target={target} enable={enable}')

        if cmd in ('activation', 'activate', 'calibration', 'calibrate', 'stop'):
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
            # spec path: target_positions를 비워서 wheelleg_control_node가
            # poses.yaml(legacy) 시퀀스를 끝까지 실행하도록 한다.
            # action server 준비 타이밍과 무관하게 요청 수신 자체는 성공으로 응답한다.
            # (실제 동작은 wheelleg_control_node가 joint_states_desired publish)
            # 포즈 시퀀스(stand/land/horizontal/vertical)는 세그먼트가 여러 개라 duration을 넉넉히 준다.
            seq_duration = 6.0 if cmd in ('stand', 'land', 'horizontal', 'vertical', 'default') else 2.0
            try:
                self.send_wheelleg_goal(cmd, [], seq_duration)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'wheelleg goal send failed (ignored, command accepted): {exc}')
            # legacy path compatibility (run_wheelleg_controller_obov topic command)
            legacy = String()
            legacy_map = {
                'default': 'default',
                'stand': 'stand',
                'land': 'land',
                'horizontal': 'horizontal',
                'vertical': 'vertical',
            }
            legacy.data = legacy_map.get(cmd, cmd)
            self._legacy_stand_cmd_pub.publish(legacy)
            response.success = True
            response.message = f'수신 완료: {cmd}'
            return response

        if cmd in ('forward', 'backward', 'left', 'right', 'stop'):
            seq_duration = 3.0
            try:
                self.send_wheelleg_goal(cmd, [], seq_duration)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'wheelleg goal send failed (ignored, command accepted): {exc}')
            response.success = True
            response.message = f'수신 완료: {cmd}'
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
        if head in ('calibrate', 'calibration', 'activate', 'activation', 'stop'):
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
            duration = float(parts[2]) if len(parts) > 2 else 2.0
            self.send_wheelleg_goal(mode, [], duration)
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

    def _on_joint_can(self, msg: JointState) -> None:
        self._last_joint_state = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self._last_pose = msg

    def _on_leg_pose(self, msg: PointStamped) -> None:
        # placeholder: collected for future status/monitoring
        _ = msg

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
    def send_wheelleg_goal(self, mode: str, target_positions: list[float], duration: float) -> bool:
        """Send MoveLegs goal to wheelleg_control_node.

        Returns True when goal send was attempted/accepted path is available.
        (UI/service 응답은 상위에서 '수신 완료'로 처리)
        """
        goal = MoveLegs.Goal()
        goal.mode = mode
        goal.target_positions = [float(v) for v in target_positions]
        goal.duration = float(duration)

        # server 준비를 짧게 기다리되, 안 떠도 명령 수신은 성공으로 처리할 수 있게
        # 비동기로 재시도 전송한다.
        def _send_now() -> None:
            send_future = self._wheelleg_client.send_goal_async(
                goal,
                feedback_callback=self._on_wheelleg_feedback,
            )
            send_future.add_done_callback(self._on_wheelleg_goal_response)

        if self._wheelleg_client.server_is_ready() or self._wheelleg_client.wait_for_server(timeout_sec=0.2):
            _send_now()
            return True

        self.get_logger().warn('wheelleg action server not ready yet; retrying goal send in background')

        def _retry():
            # 최대 몇 초간 재시도
            for _ in range(30):  # 3초
                if self._wheelleg_client.server_is_ready() or self._wheelleg_client.wait_for_server(timeout_sec=0.1):
                    try:
                        _send_now()
                        self.get_logger().info(f'wheelleg goal sent after retry: mode={mode}')
                    except Exception as exc:  # noqa: BLE001
                        self.get_logger().warn(f'wheelleg delayed goal send failed: {exc}')
                    return
            self.get_logger().warn(f'wheelleg goal retry timeout (mode={mode})')

        threading.Thread(target=_retry, daemon=True).start()
        return True

    def _on_wheelleg_goal_response(self, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Wheelleg goal rejected')
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_wheelleg_result)

    def _on_wheelleg_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        # TODO: publish remaining/progress to UI.
        self._publish_status(f'wheelleg progress={fb.progress:.2f}')

    def _on_wheelleg_result(self, future) -> None:
        result = future.result().result
        self.get_logger().info(f'Wheelleg result: success={result.success} elapsed={result.elapsed_time:.2f}s')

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
