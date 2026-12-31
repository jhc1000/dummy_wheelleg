"""wheelleg_control_node (Action Server - wheel-leg 16 motors)

Role (doc1 #2, doc2 #4):
- Manages wheel-leg motion commands (16 leg joints + optionally wheels, per your design).
- Receives MoveLegs action goals from robot_control_node.
- Publishes desired leg positions from the target joint values.
- Computes next joint targets (IK/trajectory) and publishes JointState (joint_states_desired) to robot_can_node.
- Handles cancel/abort safely: ALWAYS send STOP/HOLD before returning canceled/aborted.
- Preemption: a new goal aborts the running one; only the latest goal is executed.
  (No STOP on preemption: the new goal takes over from the last command.)

Doc1 note:
- 16 motors share same control pattern -> can be managed in one node with a loop.
- If you later split to 4 nodes (1 per leg), keep the same execute/cancel structure.
"""

from __future__ import annotations

import math
import os
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PointStamped, PoseStamped
from robot_interfaces.action import MoveLegs, MovePosition
from robot_interfaces.srv import RobotCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .WheellegController.wheelleg_pose_sequences import WheellegPoseSequences
from .WheellegController.wheelleg_kinematics import WheellegKinematics


class WheellegControlNode(Node, WheellegPoseSequences):
    def __init__(self) -> None:
        super().__init__('wheelleg_control_node')

        # -----------------------------
        # Parameters
        # -----------------------------
        self.declare_parameter('action_name', '/wheelleg/move_legs')
        self.declare_parameter('position_action_name', '/wheelleg/move_position')
        self.declare_parameter('joint_states_desired_topic', '/wheelleg/joint_states_desired')  # spec
        self.declare_parameter('command_service_name', '/wheelleg/control_node_command')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('urdf_path', '')
        # 외부 위치 추정기가 PoseStamped를 제공할 때만 연결한다.
        self.declare_parameter('robot_pose_source_topic', '')
        self.declare_parameter('wheel_speed', 10.0)        # 바퀴 최대 속도 (UI에서 변경 가능)
        self.declare_parameter('wheel_speed_limit', 30.0)  # UI 입력 허용 상한
        # 반응 속도 튜닝
        self.declare_parameter('max_segment_duration', 0.7)  # [s] 포즈 1개로 이동하는 최대 시간
        self.declare_parameter('wheel_ramp_duration', 0.0)   # [s] 바퀴 가속 시간 (0 = 즉시 목표 속도)
        # 12 leg joints + 4 wheels (spec namespaces share wheelleg)
        self.declare_parameter('motor_names', [f'wheelleg_q{i+1}' for i in range(12)])
        self.declare_parameter('wheel_names', ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr'])

        action_name = self.get_parameter('action_name').value
        cmd_topic = self.get_parameter('joint_states_desired_topic').value
        service_name = self.get_parameter('command_service_name').value
        self._rate = float(self.get_parameter('control_rate_hz').value)
        self._wheel_speed = float(self.get_parameter('wheel_speed').value)
        self._wheel_speed_limit = float(self.get_parameter('wheel_speed_limit').value)
        self._max_seg_duration = max(float(self.get_parameter('max_segment_duration').value), 0.05)
        self._wheel_ramp = max(float(self.get_parameter('wheel_ramp_duration').value), 0.0)
        self._motor_names = list(self.get_parameter('motor_names').value)
        self._wheel_names = list(self.get_parameter('wheel_names').value)
        self.add_on_set_parameters_callback(self._validate_control_parameters)
        self.add_post_set_parameters_callback(self._apply_control_parameters)

        # -----------------------------
        # Runtime state (spec interface)
        # -----------------------------
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        # preemption: 최신 goal만 실행
        self._active_goal = None                # 가장 최근에 수락된 goal
        self._revoked_goal_ids = set()
        self._command_lock = threading.RLock()  # STOP과 명령 발행을 원자적으로 처리
        # Legacy 기본 자세(stand/land 명령 전 초기값)와 동일하게 맞춤
        self._default_leg_positions = [0.0, -180.0, -130.0, 0.0, 180.0, 130.0, 0.0, 180.0, 130.0, 0.0, -180.0, -130.0]
        self._leg_frames = ['LF', 'RF', 'LR', 'RR']
        self._kinematics = None
        try:
            urdf_path = self.get_parameter('urdf_path').value or os.path.join(
                get_package_share_directory('robot_description'), 'urdf', 'dummy_wheelleg.urdf')
            self._kinematics = WheellegKinematics(urdf_path)
        except (OSError, KeyError, ValueError, LookupError) as exc:
            self.get_logger().error(f'wheelleg FK unavailable: {exc}')


        # -----------------------------
        # Communication
        # -----------------------------
        # 기본 노드는 CAN 상태를 구독하지 않고 목표 궤적만 발행한다.
        self._cmd_pub = self.create_publisher(JointState, cmd_topic, 10)
        self._robot_pose_pub = self.create_publisher(PoseStamped, '/wheelleg/robot_pose', 10)
        pose_source = self.get_parameter('robot_pose_source_topic').value
        if pose_source == '/wheelleg/robot_pose':
            self.get_logger().warn('robot_pose_source_topic must differ from /wheelleg/robot_pose')
        elif pose_source:
            self.create_subscription(
                PoseStamped, pose_source, self._robot_pose_pub.publish, 10,
                callback_group=self._cb_group)

        # Spec pose topics (LF,RF,LR,RR)
        self._leg_pose_des_pubs = {f: self.create_publisher(PointStamped, f'/wheelleg/{f}_leg_pose_desired', 10) for f in self._leg_frames}

        self.create_service(RobotCommand, service_name, self._on_control_command, callback_group=self._cb_group)
        self.create_subscription(
            String, '/wheelleg/stop', self._on_stop, 10, callback_group=self._cb_group)

        self._position_action_server = ActionServer(
            self, MovePosition, self.get_parameter('position_action_name').value,
            execute_callback=self.execute_callback, goal_callback=self.position_goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback, callback_group=self._cb_group,
        )
        self._action_server = ActionServer(
            self,
            MoveLegs,
            action_name,
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._cb_group,
        )
        # -----------------------------

        # 초기/유지 상태 publish (Gazebo controller가 늦게 뜨는 경우 대비)
        # 초기 자세를 legacy(run_wheelleg_controller_obov)와 동일하게 유지
        self._last_leg_cmd = list(self._default_leg_positions)
        self._last_wheel_cmd = [0.0] * len(self._wheel_names)
        self._pose_sequences = self._load_pose_sequences()
        self._publish_joint_commands(self._last_leg_cmd, self._last_wheel_cmd)
        self.create_timer(0.1, self._republish_last_command)
        self.get_logger().info(f'wheelleg_control_node ready (action={action_name})')

    def goal_callback(self, goal_request: MoveLegs.Goal) -> GoalResponse:
        self.get_logger().info(f'Wheelleg goal request: mode={goal_request.mode}')
        if (goal_request.mode or '').strip().lower() in ('forward', 'backward', 'left', 'right'):
            self.get_logger().warn('Use /wheelleg/move_position for persistent wheel motion')
            return GoalResponse.REJECT
        if (not math.isfinite(goal_request.duration) or goal_request.duration <= 0 or
                (goal_request.target_positions and
                 (len(goal_request.target_positions) != len(self._motor_names) or
                  not all(math.isfinite(v) for v in goal_request.target_positions)))):
            self.get_logger().warn('Invalid wheelleg goal duration or positions')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def position_goal_callback(self, goal_request: MovePosition.Goal) -> GoalResponse:
        direction = (goal_request.target_x, goal_request.target_y, goal_request.target_z)
        allowed = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0),
                   (0.0, 1.0, 0.0), (0.0, 0.0, 0.0))
        if direction not in allowed:
            self.get_logger().warn(f'Unsupported wheel direction: {direction}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    @staticmethod
    def _is_position_goal(goal_handle):
        return hasattr(goal_handle.request, 'target_x')

    def handle_accepted_callback(self, goal_handle) -> None:
        with self._command_lock:
            goal_key = bytes(goal_handle.goal_id.uuid).hex()
            if goal_key in self._revoked_goal_ids:
                self._revoked_goal_ids.discard(goal_key)
                goal_handle.execute()
                return
            with self._lock:
                if self._active_goal is not None and self._active_goal.is_active:
                    self.get_logger().info('New goal received; preempting previous goal.')
                self._active_goal = goal_handle
            # 기존 stop action도 실행 잠금을 기다리지 않고 즉시 정지한다.
            request = goal_handle.request
            if ((self._is_position_goal(goal_handle) and
                 (request.target_x, request.target_y, request.target_z) == (0.0, 0.0, 0.0)) or
                    (not self._is_position_goal(goal_handle) and (request.mode or '').strip().lower() == 'stop')):
                self._publish_stop_commands()
        goal_handle.execute()

    def _on_stop(self, msg: String) -> None:
        with self._command_lock:
            self._revoked_goal_ids.update(msg.data.split())
            self._stop_motion()

    def _stop_motion(self) -> None:
        with self._command_lock:
            with self._lock:
                self._active_goal = None
            self._publish_stop_commands()

    def _publish_motion_commands(self, goal_handle, positions, wheels) -> bool:
        # 검사와 발행 사이에 STOP이 끼어들어 이전 목표가 재발행되는 것을 방지한다.
        with self._command_lock:
            if self._is_preempted(goal_handle) or goal_handle.is_cancel_requested:
                return False
            self._publish_joint_commands(positions, wheels)
            return True

    def _is_preempted(self, goal_handle) -> bool:
        with self._lock:
            return self._active_goal is not goal_handle

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Cancel requested for wheelleg goal')
        return CancelResponse.ACCEPT

    def _on_control_command(self, request: RobotCommand.Request, response: RobotCommand.Response):
        cmd = (request.command or '').strip().lower()
        if cmd == 'stop' and request.enable:
            self._stop_motion()
            response.success = True
            response.message = 'wheelleg stopped'
            return response
        if cmd in ('calibration', 'calibrate') and request.enable:
            with self._command_lock:
                with self._lock:
                    self._active_goal = None
                self._publish_joint_commands([0.0] * len(self._motor_names))
            response.success = True
            response.message = 'wheelleg calibration: zero target published'
            return response
        if cmd == 'set_wheel_speed':
            return self._set_wheel_speed(request.target, response)
        response.success = True
        response.message = f'wheelleg accepted: {request.command}'
        return response

    def _validate_control_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'wheel_speed':
                if (not isinstance(parameter.value, (int, float)) or
                        not math.isfinite(parameter.value) or
                        not 0.0 <= parameter.value <= self._wheel_speed_limit):
                    return SetParametersResult(successful=False, reason='wheel_speed outside allowed range')
        return SetParametersResult(successful=True)

    def _apply_control_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'wheel_speed':
                self._wheel_speed = float(parameter.value)

    def _set_wheel_speed(self, text: str, response):
        try:
            speed = float(text)
        except ValueError:
            speed = math.nan
        # nan/inf, 음수, 상한 초과는 거부
        if not (math.isfinite(speed) and 0.0 <= speed <= self._wheel_speed_limit):
            response.success = False
            response.message = f'wheel speed must be 0 ~ {self._wheel_speed_limit:g} (got {text})'
            return response
        result = self.set_parameters([Parameter('wheel_speed', value=speed)])[0]
        if not result.successful:
            response.success = False
            response.message = result.reason
            return response
        response.success = True
        response.message = f'wheel speed set to {speed:g} (applies from next move)'
        return response

    def execute_callback(self, goal_handle):
        # 오래된 실행은 즉시 선점 여부를 확인한다. 발행은 _command_lock으로 보호한다.
        if self._is_position_goal(goal_handle):
            return self._execute_position_motion(goal_handle)
        return self._execute_motion(goal_handle)

    def _execute_position_motion(self, goal_handle):
        start = self.get_clock().now()
        result = MovePosition.Result()
        goal = goal_handle.request
        direction = (goal.target_x, goal.target_y, goal.target_z)
        v = self._wheel_speed
        wheel_targets = {
            (1.0, 0.0, 0.0): [v, v, v, v],
            (-1.0, 0.0, 0.0): [-v, -v, -v, -v],
            (0.0, -1.0, 0.0): [v, -v, -v, v],
            (0.0, 1.0, 0.0): [-v, v, v, -v],
            (0.0, 0.0, 0.0): [0.0] * len(self._wheel_names),
        }
        with self._command_lock:
            if not self._publish_motion_commands(goal_handle, list(self._last_leg_cmd), wheel_targets[direction]):
                goal_handle.abort()
                result.message = 'Wheel motion preempted'
                return result
        if direction == (0.0, 0.0, 0.0):
            goal_handle.succeed()
            result.success = True
            result.message = 'Wheelleg stopped'
            result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
            return result

        # duration은 사용하지 않는다. 타이머가 최신 목표를 계속 발행한다.
        while rclpy.ok():
            with self._command_lock:
                if self._is_preempted(goal_handle):
                    goal_handle.abort()
                    result.message = 'Wheel motion preempted'
                    break
                if goal_handle.is_cancel_requested:
                    self._stop_motion()
                    goal_handle.canceled()
                    result.message = 'Wheel motion canceled'
                    break
            time.sleep(1.0 / max(self._rate, 1.0))
        else:
            with self._command_lock:
                if not self._is_preempted(goal_handle):
                    self._stop_motion()
            if goal_handle.is_active:
                goal_handle.abort()
            result.message = 'ROS shutdown'
        result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
        return result

    def _abort_preempted(self, goal_handle, result, start):
        self.get_logger().warn('Wheelleg goal preempted by a newer goal.')
        goal_handle.abort()
        result.success = False
        result.message = 'Preempted by a newer goal'
        result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
        with self._lock:
            result.current_positions = list(self._last_leg_cmd)
        return result

    def _execute_motion(self, goal_handle):
        goal = goal_handle.request
        start = self.get_clock().now()
        feedback = MoveLegs.Feedback()
        result = MoveLegs.Result()

        # 대기하는 동안 더 새로운 goal이 들어왔으면 시작하지 않음
        if self._is_preempted(goal_handle) and not goal_handle.is_cancel_requested:
            return self._abort_preempted(goal_handle, result, start)

        # stop은 보간 없이 즉시 바퀴 0 + 현재 자세 hold
        if (goal.mode or '').strip().lower() == 'stop' and not goal_handle.is_cancel_requested:
            with self._command_lock:
                if self._is_preempted(goal_handle):
                    return self._abort_preempted(goal_handle, result, start)
                self._publish_stop_commands()
            goal_handle.succeed()
            result.success = True
            result.message = 'Wheelleg stopped'
            result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
            with self._lock:
                result.current_positions = list(self._last_leg_cmd)
            return result

        total_duration = max(float(goal.duration), 0.1)
        rate = max(self._rate, 1.0)
        dt = 1.0 / rate
        mode = (goal.mode or '').strip().lower()
        with self._lock:
            current = list(self._last_leg_cmd)
            # 마지막으로 보낸 바퀴 속도에서 이어서 ramp
            current_wheels = list(self._last_wheel_cmd)

        # mode 기반 wheel 속도(스켈레톤): UI/robot_control_node에서 mode만 보내는 경우 대응
        v = self._wheel_speed
        wheel_modes = {
            'forward':  [v, v, v, v],
            'backward': [-v, -v, -v, -v],
            'left':     [v, -v, -v, v],
            'right':    [-v, v, v, -v],
            'stop':     [0.0, 0.0, 0.0, 0.0],
        }
        is_wheel_mode = mode in wheel_modes
        wheel_target = wheel_modes[mode] if is_wheel_mode else [0.0] * len(self._wheel_names)
        if not is_wheel_mode:
            # 바퀴 이동 모드가 아니면 이전 forward 속도 잔여분을 즉시 0으로 리셋
            current_wheels = [0.0] * len(self._wheel_names)

        # legacy와 동일한 포즈 시퀀스(poses.yaml) 우선 사용.
        # - land/stand는 중간 자세를 순서대로 보내야 실제 로봇/시각화가 자연스럽게 움직임.
        # - target_positions가 명시되면 그 값을 단일 목표로 사용(호환).
        def _to_float_list(values, length=12):
            try:
                nums = [float(v) for v in list(values)]
            except Exception:
                return None
            if len(nums) < length:
                return None
            return nums[:length]

        sequence = []
        if goal.target_positions:
            one = _to_float_list(goal.target_positions, len(self._motor_names))
            if one is not None:
                sequence = [one]
        if not sequence:
            sequence = self._get_pose_sequence(mode)

        if not sequence:
            # yaml에 없거나 모드 미지정이면 현재 자세 유지
            sequence = [list(current)]

        final_target = sequence[-1]

        # legacy stand_command.move_to_pose()처럼 "현재 -> pose1 -> pose2 -> ..." 순차 보간
        segment_count = max(len(sequence), 1)
        seg_duration = total_duration / segment_count
        if not is_wheel_mode and not goal.target_positions:
            # 기존 모드 직접 호출의 호환 경로에만 구간 상한을 적용한다.
            seg_duration = min(seg_duration, self._max_seg_duration)
        steps = max(int(round(seg_duration * rate)), 1)
        next_tick = time.monotonic()
        for seg_idx, target in enumerate(sequence):
            target = _to_float_list(target, len(self._motor_names)) or list(current)
            if len(target) < len(self._motor_names):
                target = target + current[len(target):]
            target = target[:len(self._motor_names)]

            for i in range(steps):
                if goal_handle.is_cancel_requested:
                    self.get_logger().warn('Wheelleg goal canceled; sending STOP.')
                    with self._command_lock:
                        if not self._is_preempted(goal_handle):
                            self._publish_stop_commands()
                    goal_handle.canceled()
                    result.success = False
                    result.message = 'Canceled by request'
                    result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
                    with self._lock:
                        result.current_positions = list(self._last_leg_cmd)
                    return result

                if self._is_preempted(goal_handle):
                    return self._abort_preempted(goal_handle, result, start)

                alpha = (i + 1) / steps
                cmd_positions = [current[j] + alpha * (target[j] - current[j]) for j in range(len(self._motor_names))]
                global_alpha = min(1.0, ((seg_idx * steps) + (i + 1)) / max(steps * segment_count, 1))
                if is_wheel_mode:
                    # 전체 duration이 아니라 짧은 ramp 시간 안에 목표 속도 도달
                    elapsed = (seg_idx * steps + i + 1) * dt
                    wheel_alpha = min(1.0, elapsed / self._wheel_ramp) if self._wheel_ramp > 0.0 else 1.0
                    wheel_cmd = [
                        current_wheels[j] + wheel_alpha * (wheel_target[j] - current_wheels[j])
                        for j in range(len(self._wheel_names))
                    ]
                else:
                    wheel_cmd = [0.0] * len(self._wheel_names)

                if not self._publish_motion_commands(goal_handle, cmd_positions, wheel_cmd):
                    return self._abort_preempted(goal_handle, result, start)

                feedback.progress = float(global_alpha)
                feedback.remaining = [float(t - c) for t, c in zip(final_target, cmd_positions)]
                if (i + 1) % max(1, int(rate / 5)) == 0 or i + 1 == steps:
                    goal_handle.publish_feedback(feedback)
                # publish에 걸린 시간만큼 빼고 대기 (루프가 점점 늘어지지 않도록)
                next_tick += dt
                time.sleep(max(0.0, next_tick - time.monotonic()))

            # 다음 세그먼트 시작점은 현재 목표점
            current = list(target)

        # hold last commanded target, but always stop wheels on completion.
        hold = list(sequence[-1])
        hold_wheels = [0.0] * len(self._wheel_names)
        if not self._publish_motion_commands(goal_handle, hold, hold_wheels):
            return self._abort_preempted(goal_handle, result, start)
        goal_handle.succeed()
        result.success = True
        result.message = f'Wheelleg mode={goal.mode} done ({len(sequence)} poses)'
        result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
        result.current_positions = list(self._last_leg_cmd)
        return result

    def _publish_joint_commands(self, joint_positions: list[float], wheel_commands: list[float] | None = None) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        wheels = wheel_commands if wheel_commands is not None else [0.0] * len(self._wheel_names)
        leg = [float(v) for v in joint_positions[:len(self._motor_names)]]
        wheel = [float(v) for v in wheels[:len(self._wheel_names)]]
        self._last_leg_cmd = list(leg)
        self._last_wheel_cmd = list(wheel)
        js.name = list(self._motor_names) + list(self._wheel_names)
        # leg: position, wheel: velocity 필드에도 넣어 bridge/RViz 호환
        js.position = leg + wheel
        js.velocity = [0.0] * len(self._motor_names) + wheel
        self._cmd_pub.publish(js)
        self._publish_leg_poses(leg, desired=True)

    def _republish_last_command(self) -> None:
        # STOP과 재전송이 동시에 실행되어 이전 바퀴 명령이 나가지 않도록 한다.
        with self._command_lock:
            leg = list(self._last_leg_cmd)
            wheel = list(self._last_wheel_cmd)
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(self._motor_names) + list(self._wheel_names)
            js.position = leg + wheel
            js.velocity = [0.0] * len(self._motor_names) + wheel
            self._cmd_pub.publish(js)

    def _publish_stop_commands(self) -> None:
        with self._command_lock:
            self._publish_joint_commands(list(self._last_leg_cmd), [0.0] * len(self._wheel_names))

        self.get_logger().info('Published STOP/HOLD commands for wheelleg motors.')

    def _publish_point(self, pub, xyz):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x, msg.point.y, msg.point.z = [float(v) for v in xyz]
        pub.publish(msg)

    def _publish_leg_poses(self, positions, desired=True):
        # 기본 노드는 목표 관절값에서 계산한 좌표만 발행한다.
        if self._kinematics is None:
            return
        try:
            centers = self._kinematics.wheel_centers(positions)
        except ValueError as exc:
            self.get_logger().warn(f'cannot publish leg positions: {exc}')
            return
        for frame, xyz in centers.items():
            self._publish_point(self._leg_pose_des_pubs[frame], xyz)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WheellegControlNode()
    # TODO: doc1 recommends num_threads >= 4~8 depending on concurrent actions.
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