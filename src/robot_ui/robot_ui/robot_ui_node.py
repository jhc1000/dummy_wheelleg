"""robot_ui_node (spec-aligned)

`robot_node_interfaces_component.md` 기준 UI/명령 노드.

- PyQt 창(`wheelleg_ui_window.py`)을 띄워 spec 서비스/액션을 호출한다.
- headless 환경에서는 기존처럼 `--ros-args` 기반 1회성 서비스 호출만 수행한다.

Usage examples:
  # GUI (기본): 한 번의 Qt 이벤트 루프 안에서 rclpy.spin_once를 주기적으로 호출
  ros2 run robot_ui robot_ui_node

  # Headless 1회성 호출
  ros2 run robot_ui robot_ui_node --ros-args -p show_window:=false \
    -p command:=activation -p target:=robot -p enable:=true
"""
from __future__ import annotations

import os
import signal
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from robot_interfaces.action import MoveLegs, MovePosition
from robot_interfaces.srv import RobotCommand


class RobotUiNode(Node):
    """UI 버튼/CLI 명령을 spec 서비스·액션으로 중계하는 노드."""

    def __init__(self) -> None:
        super().__init__('robot_ui_node')

        # ------------------------------------------------------------------
        # Parameters
        # ------------------------------------------------------------------
        self.declare_parameter('can_command_service', '/can_node_command')
        self.declare_parameter('control_command_service', '/robot/control_node_command')
        self.declare_parameter('ascender_command_service', '/ascender/control_node_command')
        self.declare_parameter('wheelleg_command_service', '/wheelleg/control_node_command')
        self.declare_parameter('ascender_action_name', '/ascender/move_position')
        self.declare_parameter('wheelleg_action_name', '/wheelleg/move_legs')
        self.declare_parameter('ascender_pose_topic', '/ascender/robot_pose')

        # 기존 CLI(1회성 호출) 호환용 파라미터
        self.declare_parameter('service', '/robot/control_node_command')
        self.declare_parameter('command', '')
        self.declare_parameter('target', '')
        self.declare_parameter('enable', True)
        self.declare_parameter('call_on_start', True)

        # DISPLAY가 없으면 자동 headless; 강제 끄기/켜기는 show_window 파라미터 사용
        self.declare_parameter('show_window', bool(os.environ.get('DISPLAY', '')))

        # ------------------------------------------------------------------
        # Service clients
        # ------------------------------------------------------------------
        self._can_cmd_client = self.create_client(
            RobotCommand, self.get_parameter('can_command_service').value)
        self._control_cmd_client = self.create_client(
            RobotCommand, self.get_parameter('control_command_service').value)
        self._asc_cmd_client = self.create_client(
            RobotCommand, self.get_parameter('ascender_command_service').value)
        self._wleg_cmd_client = self.create_client(
            RobotCommand, self.get_parameter('wheelleg_command_service').value)

        self._clients_by_name = {
            self.get_parameter('can_command_service').value: self._can_cmd_client,
            self.get_parameter('control_command_service').value: self._control_cmd_client,
            self.get_parameter('ascender_command_service').value: self._asc_cmd_client,
            self.get_parameter('wheelleg_command_service').value: self._wleg_cmd_client,
        }
        self._service = str(self.get_parameter('service').value)
        self._one_shot_client = self._clients_by_name.get(self._service)
        if self._one_shot_client is None:
            self._one_shot_client = self.create_client(RobotCommand, self._service)

        # ------------------------------------------------------------------
        # Action clients
        # ------------------------------------------------------------------
        self._ascender_client = ActionClient(
            self, MovePosition, self.get_parameter('ascender_action_name').value)
        self._wheelleg_client = ActionClient(
            self, MoveLegs, self.get_parameter('wheelleg_action_name').value)
        self._goal_handles: dict[str, object] = {}
        self.log_listener = None  # UI 창이 등록하는 로그 콜백

        # UI 방향키가 "현재 위치 기준 delta"를 보낼 수 있도록 pose 캐시
        self._ascender_position = [0.0, 0.0, 0.0]
        self.create_subscription(
            PoseStamped,
            self.get_parameter('ascender_pose_topic').value,
            self._on_ascender_pose,
            10,
        )

        self._sent = False
        self._shutdown_requested = False
        self._show_window = bool(self.get_parameter('show_window').value)
        self.create_timer(0.2, self._tick)
        self.get_logger().info(
            f'robot_ui_node ready (control={self._service}, gui={self._show_window})')

    def _report(self, text: str, level: str = 'info') -> None:
        """터미널 로그 + UI 로그 창에 동시에 남긴다."""
        logger = self.get_logger()
        # rclpy는 같은 호출 위치에서 severity를 바꾸면 에러가 나므로 분기해서 호출
        if level == 'error':
            logger.error(text)
        elif level == 'warn':
            logger.warn(text)
        else:
            logger.info(text)
        if self.log_listener is not None:
            self.log_listener(text)

    # ------------------------------------------------------------------
    # CLI one-shot (기존 동작 유지)
    # ------------------------------------------------------------------
    def _tick(self) -> None:
        if self._sent or not bool(self.get_parameter('call_on_start').value):
            return
        cmd = str(self.get_parameter('command').value).strip()
        if not cmd:
            return  # idle; UI window 또는 CLI 명령 대기
        if not self._one_shot_client.service_is_ready():
            self.get_logger().info('waiting for service...', throttle_duration_sec=2.0)
            return
        req = RobotCommand.Request()
        req.command = cmd
        req.target = str(self.get_parameter('target').value)
        req.enable = bool(self.get_parameter('enable').value)
        future = self._one_shot_client.call_async(req)
        future.add_done_callback(lambda f: self._on_service_response(f, 'cli'))
        self._sent = True
        self.get_logger().info(f'sent: {req.command} target={req.target} enable={req.enable}')

    def _on_ascender_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self._ascender_position = [float(p.x), float(p.y), float(p.z)]

    # ------------------------------------------------------------------
    # Service helpers (UI -> nodes)
    # ------------------------------------------------------------------
    def _call_robot_command(self, client, command: str, target: str,
                            enable: bool, label: str) -> bool:
        if not client.service_is_ready():
            self._report(f'{label} service not ready: {client.srv_name}', 'warn')
            return False
        req = RobotCommand.Request()
        req.command = command
        req.target = target
        req.enable = bool(enable)
        future = client.call_async(req)
        future.add_done_callback(lambda f, name=label: self._on_service_response(f, name))
        return True

    def _on_service_response(self, future, label: str) -> None:
        try:
            res = future.result()
            self._report(f'[{label}] success={res.success} message="{res.message}"')
        except Exception as exc:  # noqa: BLE001
            self._report(f'[{label}] service call failed: {exc}', 'error')
        finally:
            # CLI one-shot 모드(-p command:=...)에서는 응답 후 자동 종료
            if label == 'cli' and str(self.get_parameter('command').value).strip():
                self._shutdown_requested = True

    def send_can_command(self, command: str, target: str = '', enable: bool = True) -> bool:
        """/can_node_command (activation / calibration / stop)."""
        return self._call_robot_command(
            self._can_cmd_client, command, target, enable, 'can')

    def send_control_command(self, command: str, target: str = '',
                             enable: bool = True) -> bool:
        """*/robot/control_node_command (mode, land/stand/...)."""
        return self._call_robot_command(
            self._control_cmd_client, command, target, enable, 'control')

    def set_wheel_speed(self, speed: float) -> bool:
        """wheelleg_control_node의 바퀴 최대 속도 변경 (값은 target 필드로 전달)."""
        return self._call_robot_command(
            self._wleg_cmd_client, 'set_wheel_speed', str(float(speed)), True, 'wheel speed')

    def send_subsystem_command(self, subsystem: str, command: str,
                               enable: bool = True) -> bool:
        """`/ascender|wheelleg/control_node_command` 로 명령 전달."""
        client = self._asc_cmd_client if subsystem == 'ascender' else self._wleg_cmd_client
        return self._call_robot_command(client, command, subsystem, enable, subsystem)

    # ------------------------------------------------------------------
    # Action helpers (UI -> control nodes)
    # ------------------------------------------------------------------
    def send_ascender_command(self, dx: float, dy: float, dz: float,
                              duration: float = 1.0) -> bool:
        """현재 pose 기준 delta를 MovePosition absolute goal로 변환해 전송."""
        if not self._ascender_client.server_is_ready():
            self.get_logger().warn(
                f'{self._ascender_client.action_name} action server not ready')
            return False
        goal = MovePosition.Goal()
        goal.target_x = self._ascender_position[0] + float(dx)
        goal.target_y = self._ascender_position[1] + float(dy)
        goal.target_z = self._ascender_position[2] + float(dz)
        goal.duration = max(float(duration), 0.1)

        future = self._ascender_client.send_goal_async(
            goal, feedback_callback=self._on_ascender_feedback)
        future.add_done_callback(
            lambda f: self._on_goal_response(f, 'ascender', self._ascender_client))
        self.get_logger().info(
            f'send ascender goal=({goal.target_x:.3f}, {goal.target_y:.3f}, '
            f'{goal.target_z:.3f}) duration={goal.duration:.2f}')
        return True

    def send_wheelleg_command(self, mode: str, duration: float = 2.0,
                              target_positions: list[float] | None = None) -> bool:
        """MoveLegs goal 전송 (target_positions 없으면 현재 자세 유지 모드)."""
        if not self._wheelleg_client.server_is_ready():
            self._report('wheelleg action server not ready', 'warn')
            return False
        goal = MoveLegs.Goal()
        goal.mode = str(mode)
        goal.target_positions = [float(v) for v in (target_positions or [])]
        # stand/land/horizontal/vertical은 poses.yaml의 여러 pose를 순차 재생하므로 기본 duration을 더 길게 둠
        if not goal.target_positions and goal.mode in ('stand', 'land', 'default', 'posture1', 'posture2', 'horizontal', 'vertical', 'ascending'):
            duration = max(float(duration), 6.0)
        goal.duration = max(float(duration), 0.1)

        future = self._wheelleg_client.send_goal_async(
            goal, feedback_callback=self._on_wheelleg_feedback)
        future.add_done_callback(
            lambda f: self._on_goal_response(f, 'wheelleg', self._wheelleg_client))
        self.get_logger().info(f'send wheelleg goal mode={goal.mode} duration={goal.duration:.2f}')
        return True

    def _on_goal_response(self, future, name: str, client: ActionClient) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._report(f'[{name}] goal rejected: {exc}', 'error')
            return
        if not handle.accepted:
            self._report(f'[{name}] goal rejected by server', 'warn')
            return
        self._goal_handles[name] = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda f, label=name, h=handle: self._on_action_result(f, label, h))

    def _on_action_result(self, future, name: str, handle) -> None:
        try:
            result = future.result().result
            self._report(f'[{name}] result success={result.success} message="{result.message}"')
        except Exception as exc:  # noqa: BLE001
            self._report(f'[{name}] result failed: {exc}', 'error')
        finally:
            # 선점된 이전 goal의 결과가 새 goal의 handle을 지우지 않도록 확인
            if self._goal_handles.get(name) is handle:
                self._goal_handles.pop(name)

    def _on_ascender_feedback(self, feedback_msg) -> None:
        f = feedback_msg.feedback
        self.get_logger().info(
            f'[ascender] remaining=({f.remaining_x:.3f}, {f.remaining_y:.3f}, '
            f'{f.remaining_z:.3f}) progress={f.progress:.2f}',
            throttle_duration_sec=0.5)

    def _on_wheelleg_feedback(self, feedback_msg) -> None:
        f = feedback_msg.feedback
        self.get_logger().info(
            f'[wheelleg] progress={f.progress:.2f}', throttle_duration_sec=0.5)

    def stop_wheelleg(self) -> bool:
        """'stop' goal로 실행 중인 wheelleg 모션을 선점해 정지시킨다.

        robot_control_node가 보낸 모드 goal은 UI에 handle이 없어 cancel할 수 없으므로
        cancel 대신 선점을 사용한다. (wheelleg_control_node의 preemption 필요)
        """
        return self.send_wheelleg_command('stop', 0.1)

    def cancel_goals(self) -> None:
        """정지 버튼: 활성 액션을 취소하고 control 노드에도 stop을 알린다."""
        for name, handle in list(self._goal_handles.items()):
            try:
                handle.cancel_goal_async()
                self.get_logger().info(f'[{name}] cancel requested')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'[{name}] cancel failed: {exc}')
        self.send_subsystem_command('ascender', 'stop', True)
        self.send_subsystem_command('wheelleg', 'stop', True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotUiNode()

    app = None
    window = None
    timer = None

    if node._show_window:
        try:
            from PyQt5.QtCore import QTimer
            from PyQt5.QtWidgets import QApplication

            from .submodule.wheelleg_ui_window import WheellegUiWindow

            app = QApplication.instance() or QApplication(sys.argv[:1])
            window = WheellegUiWindow(node)
            window.show()

            # Qt 이벤트 루프에서 rclpy 콜백(서비스/액션 응답 포함)을 처리.
            # shutdown 이후 timer가 남아 spin_once를 호출하면 rcl wait set 에러가 나므로
            # ok() 가드 + 종료 시 timer 정지를 함께 둔다.
            def _spin_ros() -> None:
                if rclpy.ok():
                    try:
                        # spin_once는 콜백을 하나만 처리하므로 feedback이 밀리지 않게 반복
                        for _ in range(10):
                            rclpy.spin_once(node, timeout_sec=0.0)
                    except Exception:
                        # shutdown race 등은 종료 경로에서 무시
                        if rclpy.ok():
                            raise

            timer = QTimer()
            timer.timeout.connect(_spin_ros)
            timer.start(20)

            # Ctrl+C / 창 종료 시 Qt 루프를 먼저 빠져나오게 해서 rclpy shutdown과 충돌 방지
            signal.signal(signal.SIGINT, lambda *_: app.quit())
            app.aboutToQuit.connect(timer.stop)
            node.get_logger().info('PyQt UI window opened')
        except Exception as exc:  # noqa: BLE001
            node.get_logger().warn(f'UI window unavailable, headless mode: {exc}')
            app = None
            window = None
            timer = None

    try:
        if window is not None and app is not None:
            app.exec_()
        else:
            while rclpy.ok() and not getattr(node, '_shutdown_requested', False):
                rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if timer is not None:
            timer.stop()
        if window is not None:
            window.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()