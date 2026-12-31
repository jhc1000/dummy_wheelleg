"""wheelleg_control_node (Action Server - wheel-leg 16 motors)

Role (doc1 #2, doc2 #4):
- Manages wheel-leg motion commands (16 leg joints + optionally wheels, per your design).
- Receives MoveLegs action goals from robot_control_node.
- Subscribes to motor states from robot_can_node and estimates leg endpoint positions.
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
from ament_index_python.packages import get_package_share_directory

from geometry_msgs.msg import PointStamped, PoseStamped
from robot_interfaces.msg import MotorStateArray
from robot_interfaces.action import MoveLegs
from robot_interfaces.srv import RobotCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .WheellegController.wheelleg_pose_sequences import WheellegPoseSequences
from .WheellegController.wheelleg_kinematics import WheellegKinematics
from .WheellegController.wheelleg_feedback import WheellegFeedbackHealth


class WheellegControlNode(Node, WheellegPoseSequences):
    def __init__(self) -> None:
        super().__init__('wheelleg_control_node_can')

        # -----------------------------
        # Parameters
        # -----------------------------
        self.declare_parameter('action_name', '/wheelleg/move_legs')
        self.declare_parameter('joint_states_can_topic', '/wheelleg/joint_states_can')  # spec
        self.declare_parameter('joint_states_desired_topic', '/wheelleg/joint_states_desired')  # spec
        self.declare_parameter('joint_state_topic', '/joint_states')  # gazebo/sim
        self.declare_parameter('command_service_name', '/wheelleg/control_node_command')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('joint_feedback_timeout', 0.5)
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
        state_topic = self.get_parameter('joint_states_can_topic').value
        cmd_topic = self.get_parameter('joint_states_desired_topic').value
        joint_state_topic = self.get_parameter('joint_state_topic').value
        service_name = self.get_parameter('command_service_name').value
        self._rate = float(self.get_parameter('control_rate_hz').value)
        self._joint_feedback_timeout = max(float(self.get_parameter('joint_feedback_timeout').value), 0.01)
        self._last_joint_state_time = None
        self._wheel_speed = float(self.get_parameter('wheel_speed').value)
        self._wheel_speed_limit = float(self.get_parameter('wheel_speed_limit').value)
        self._max_seg_duration = max(float(self.get_parameter('max_segment_duration').value), 0.05)
        self._wheel_ramp = max(float(self.get_parameter('wheel_ramp_duration').value), 0.0)
        self._motor_names = list(self.get_parameter('motor_names').value)
        self._wheel_names = list(self.get_parameter('wheel_names').value)
        self._feedback_health = WheellegFeedbackHealth(self._motor_names, self._joint_feedback_timeout)

        # -----------------------------
        # Runtime state (spec interface)
        # -----------------------------
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        # preemption: 최신 goal만 실행
        self._active_goal = None                # 가장 최근에 수락된 goal
        self._revoked_goal_ids = set()
        self._command_lock = threading.RLock()  # STOP과 명령 발행을 원자적으로 처리
        self._exec_lock = threading.Lock()      # 모션 루프는 한 번에 하나만
        # Legacy 기본 자세(stand/land 명령 전 초기값)와 동일하게 맞춤
        self._default_leg_positions = [0.0, -180.0, -130.0, 0.0, 180.0, 130.0, 0.0, 180.0, 130.0, 0.0, -180.0, -130.0]
        self._latest_states: dict[str, float] = {name: 0.0 for name in (self._motor_names + self._wheel_names)}
        for n, v in zip(self._motor_names, self._default_leg_positions):
            self._latest_states[n] = float(v)
        # placeholder: joint-space leg positions (12) used by MoveLegs skeleton
        self._current_leg_positions = list(self._default_leg_positions)
        self._leg_frames = ['LF', 'RF', 'LR', 'RR']
        self._current_leg_xyz = {f: [0.0, 0.0, 0.0] for f in self._leg_frames}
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
        # CAN/spec 상태 피드백만 사용.
        # /joint_states(URDF joint 이름, rad)는 monitoring/gazebo 출력이라
        # 그대로 받으면 degree 기반 내부 상태가 깨져서 "움직였다가 초기자세로 복귀" 문제가 생김.
        self.create_subscription(MotorStateArray, '/robot/motor_states', self._on_motor_states, 1,
                                 callback_group=self._cb_group)
        self.create_subscription(JointState, state_topic, self._on_joint_state, 1, callback_group=self._cb_group)
        if joint_state_topic and joint_state_topic != state_topic and joint_state_topic not in ('/joint_states', 'joint_states'):
            self.create_subscription(JointState, joint_state_topic, self._on_joint_state, 1, callback_group=self._cb_group)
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
        self._leg_pose_pubs = {f: self.create_publisher(PointStamped, f'/wheelleg/{f}_leg_pose', 10) for f in self._leg_frames}
        self._leg_pose_des_pubs = {f: self.create_publisher(PointStamped, f'/wheelleg/{f}_leg_pose_desired', 10) for f in self._leg_frames}

        self.create_service(RobotCommand, service_name, self._on_control_command, callback_group=self._cb_group)
        self.create_subscription(
            String, '/wheelleg/stop', self._on_stop, 10, callback_group=self._cb_group)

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
        if (not math.isfinite(goal_request.duration) or goal_request.duration <= 0 or
                (goal_request.target_positions and
                 (len(goal_request.target_positions) != len(self._motor_names) or
                  not all(math.isfinite(v) for v in goal_request.target_positions)))):
            self.get_logger().warn('Invalid wheelleg goal duration or positions')
            return GoalResponse.REJECT
        if (goal_request.mode or '').strip().lower() != 'stop' and not self._feedback_available():
            self.get_logger().warn('Wheelleg goal rejected: CAN feedback unavailable')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _feedback_available(self) -> bool:
        with self._lock:
            return (self._last_joint_state_time is not None and
                    time.monotonic() - self._last_joint_state_time <= self._joint_feedback_timeout and
                    self._feedback_health.valid(self.get_clock().now().nanoseconds))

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
            if (goal_handle.request.mode or '').strip().lower() == 'stop':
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

    def _on_motor_states(self, msg: MotorStateArray) -> None:
        with self._lock:
            self._feedback_health.update(msg)

    def _on_joint_state(self, msg: JointState) -> None:
        # accept both spec names and legacy joint names
        name_map = {
            'LF_hr_joint': 'wheelleg_q1', 'LF_hp2_joint': 'wheelleg_q2', 'LF_k_joint': 'wheelleg_q3',
            'RF_hr_joint': 'wheelleg_q4', 'RF_hp2_joint': 'wheelleg_q5', 'RF_k_joint': 'wheelleg_q6',
            'LR_hr_joint': 'wheelleg_q7', 'LR_hp2_joint': 'wheelleg_q8', 'LR_k_joint': 'wheelleg_q9',
            'RR_hr_joint': 'wheelleg_q10', 'RR_hp2_joint': 'wheelleg_q11', 'RR_k_joint': 'wheelleg_q12',
            'LF_w_joint': 'wheel_fl', 'RF_w_joint': 'wheel_fr', 'LR_w_joint': 'wheel_rl', 'RR_w_joint': 'wheel_rr',
        }
        positions = {}
        for name, value in zip(msg.name, msg.position):
            n = name_map.get(name, name)
            if n in self._motor_names + self._wheel_names and math.isfinite(value):
                positions[n] = float(value)
        # 부분 메시지나 초기 기본값을 실제 다리 피드백으로 사용하지 않는다.
        if not all(name in positions for name in self._motor_names):
            return
        with self._lock:
            if not self._feedback_health.valid(self.get_clock().now().nanoseconds):
                return
            self._latest_states.update(positions)
            self._current_leg_positions = [positions[name] for name in self._motor_names]
            self._last_joint_state_time = time.monotonic()
        self._publish_leg_poses()


    def _on_control_command(self, request: RobotCommand.Request, response: RobotCommand.Response):
        cmd = (request.command or '').strip().lower()
        if cmd == 'stop' and request.enable:
            self._stop_motion()
            response.success = True
            response.message = 'wheelleg stopped'
            return response
        if cmd in ('calibration', 'calibrate') and request.enable:
            # treat current angles as zero reference
            with self._lock:
                for n in self._motor_names + self._wheel_names:
                    if n in self._latest_states:
                        self._latest_states[n] = 0.0
                self._current_leg_positions = [0.0] * len(self._motor_names)
                self._last_joint_state_time = None
            with self._command_lock:
                self._publish_joint_commands([0.0] * len(self._motor_names))
            response.success = True
            response.message = 'wheelleg calibration: current motor angles set as initial'
            return response
        if cmd == 'set_wheel_speed':
            return self._set_wheel_speed(request.target, response)
        response.success = True
        response.message = f'wheelleg accepted: {request.command}'
        return response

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
        self._wheel_speed = speed
        response.success = True
        response.message = f'wheel speed set to {speed:g} (applies from next move)'
        return response

    def execute_callback(self, goal_handle):
        # 이전 goal의 루프가 빠져나간 뒤에 시작 (두 루프가 동시에 publish하지 않도록)
        with self._exec_lock:
            return self._execute_motion(goal_handle)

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
        if not is_wheel_mode:
            # 포즈 이동은 goal.duration이 길어도 상한을 적용 (바퀴 모드의 duration은 주행 시간)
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

                if not self._feedback_available():
                    with self._command_lock:
                        if not self._is_preempted(goal_handle):
                            self._stop_motion()
                    goal_handle.abort()
                    result.success = False
                    result.message = 'CAN feedback lost'
                    result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
                    result.current_positions = list(self._last_leg_cmd)
                    return result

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
            with self._lock:
                fresh = (self._last_joint_state_time is not None and
                         time.monotonic() - self._last_joint_state_time <= self._joint_feedback_timeout and
                         self._feedback_health.valid(self.get_clock().now().nanoseconds))
                positions = list(self._current_leg_positions) if fresh else list(self._last_leg_cmd)
            if not fresh:
                self.get_logger().warn('No recent joint feedback; holding last commanded positions')
            self._publish_joint_commands(positions, [0.0] * len(self._wheel_names))

        self.get_logger().info('Published STOP/HOLD commands for wheelleg motors.')

    def _publish_point(self, pub, xyz):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x, msg.point.y, msg.point.z = [float(v) for v in xyz]
        pub.publish(msg)

    def _publish_leg_poses(self, positions=None, desired=False):
        # URDF의 바퀴 중심을 base_link 기준 미터 단위로 발행한다.
        if self._kinematics is None:
            return
        if positions is None:
            with self._lock:
                positions = list(self._current_leg_positions)
        try:
            centers = self._kinematics.wheel_centers(positions)
        except ValueError as exc:
            self.get_logger().warn(f'cannot publish leg positions: {exc}')
            return
        pubs = self._leg_pose_des_pubs if desired else self._leg_pose_pubs
        for frame, xyz in centers.items():
            if not desired:
                self._current_leg_xyz[frame] = list(xyz)
            self._publish_point(pubs[frame], xyz)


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