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
import yaml
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from robot_interfaces.action import MoveLegs
from robot_interfaces.srv import RobotCommand
from sensor_msgs.msg import JointState


class WheellegControlNode(Node):
    def __init__(self) -> None:
        super().__init__('wheelleg_control_node')

        # -----------------------------
        # Parameters
        # -----------------------------
        self.declare_parameter('action_name', '/wheelleg/move_legs')
        self.declare_parameter('joint_states_can_topic', '/wheelleg/joint_states_can')  # spec
        self.declare_parameter('joint_states_desired_topic', '/wheelleg/joint_states_desired')  # spec
        self.declare_parameter('joint_state_topic', '/joint_states')  # gazebo/sim
        self.declare_parameter('command_service_name', '/wheelleg/control_node_command')
        self.declare_parameter('control_rate_hz', 50.0)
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
        self._wheel_speed = float(self.get_parameter('wheel_speed').value)
        self._wheel_speed_limit = float(self.get_parameter('wheel_speed_limit').value)
        self._max_seg_duration = max(float(self.get_parameter('max_segment_duration').value), 0.05)
        self._wheel_ramp = max(float(self.get_parameter('wheel_ramp_duration').value), 0.0)
        self._motor_names = list(self.get_parameter('motor_names').value)
        self._wheel_names = list(self.get_parameter('wheel_names').value)

        # -----------------------------
        # Runtime state (spec interface)
        # -----------------------------
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        # preemption: 최신 goal만 실행
        self._active_goal = None                # 가장 최근에 수락된 goal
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


        # -----------------------------
        # Communication
        # -----------------------------
        # CAN/spec 상태 피드백만 사용.
        # /joint_states(URDF joint 이름, rad)는 monitoring/gazebo 출력이라
        # 그대로 받으면 degree 기반 내부 상태가 깨져서 "움직였다가 초기자세로 복귀" 문제가 생김.
        self.create_subscription(JointState, state_topic, self._on_joint_state, 10, callback_group=self._cb_group)
        if joint_state_topic and joint_state_topic != state_topic and joint_state_topic not in ('/joint_states', 'joint_states'):
            self.create_subscription(JointState, joint_state_topic, self._on_joint_state, 10, callback_group=self._cb_group)
        self._cmd_pub = self.create_publisher(JointState, cmd_topic, 10)

        # Spec pose topics (LF,RF,LR,RR)
        self._leg_pose_pubs = {f: self.create_publisher(PointStamped, f'/wheelleg/{f}_leg_pose', 10) for f in self._leg_frames}
        self._leg_pose_des_pubs = {f: self.create_publisher(PointStamped, f'/wheelleg/{f}_leg_pose_desired', 10) for f in self._leg_frames}

        self.create_service(RobotCommand, service_name, self._on_control_command, callback_group=self._cb_group)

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
        return GoalResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle) -> None:
        with self._lock:
            if self._active_goal is not None and self._active_goal.is_active:
                self.get_logger().info('New goal received; preempting previous goal.')
            self._active_goal = goal_handle
        goal_handle.execute()

    def _is_preempted(self, goal_handle) -> bool:
        with self._lock:
            return self._active_goal is not goal_handle

    def cancel_callback(self, goal_handle) -> CancelResponse:
        self.get_logger().info('Cancel requested for wheelleg goal')
        return CancelResponse.ACCEPT

    def _on_joint_state(self, msg: JointState) -> None:
        # accept both spec names and legacy joint names
        name_map = {
            'LF_hr_joint': 'wheelleg_q1', 'LF_hp2_joint': 'wheelleg_q2', 'LF_k_joint': 'wheelleg_q3',
            'RF_hr_joint': 'wheelleg_q4', 'RF_hp2_joint': 'wheelleg_q5', 'RF_k_joint': 'wheelleg_q6',
            'LR_hr_joint': 'wheelleg_q7', 'LR_hp2_joint': 'wheelleg_q8', 'LR_k_joint': 'wheelleg_q9',
            'RR_hr_joint': 'wheelleg_q10', 'RR_hp2_joint': 'wheelleg_q11', 'RR_k_joint': 'wheelleg_q12',
            'LF_w_joint': 'wheel_fl', 'RF_w_joint': 'wheel_fr', 'LR_w_joint': 'wheel_rl', 'RR_w_joint': 'wheel_rr',
        }
        with self._lock:
            for i, name in enumerate(msg.name):
                n = name_map.get(name, name)
                if (n in self._motor_names or n in self._wheel_names) and i < len(msg.position):
                    self._latest_states[n] = float(msg.position[i])
            # keep current leg joint vector in q1..q12 order
            self._current_leg_positions = [float(self._latest_states.get(n, 0.0)) for n in self._motor_names]
        self._publish_leg_poses()


    def _load_pose_sequences(self) -> dict[str, list[list[float]]]:
        """legacy WheellegController/poses.yaml을 읽어 모드별 포즈 시퀀스를 만든다."""
        candidates = [
            os.path.join(os.path.dirname(__file__), 'WheellegController', 'poses.yaml'),
        ]
        # symlink/개발환경 fallback (src/build 경로 차이 대응)
        candidates.append('/home/chan/robot_stable_ws/src/robot_control/robot_control/WheellegController/poses.yaml')
        data = {}
        used_path = None
        for poses_path in candidates:
            try:
                if not os.path.exists(poses_path):
                    continue
                with open(poses_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                used_path = poses_path
                break
            except Exception:  # noqa: BLE001
                continue
        if used_path is None:
            self.get_logger().warn(f'poses.yaml not found, using fallback sequences. candidates={candidates}')
            data = {}
        else:
            self.get_logger().info(f'Loaded pose sequences: {used_path}')

        sequences: dict[str, list[list[float]]] = {}
        if isinstance(data, dict):
            for group_name, poses in data.items():
                seq: list[list[float]] = []
                if not isinstance(poses, list):
                    continue
                for pose_item in poses:
                    if not isinstance(pose_item, dict):
                        continue
                    # 각 항목은 {"pose1": [...]} 형태
                    for _, values in pose_item.items():
                        if isinstance(values, list):
                            try:
                                nums = [float(v) for v in values]
                            except Exception:
                                continue
                            if len(nums) >= len(self._motor_names):
                                seq.append(nums[:len(self._motor_names)])
                if seq:
                    sequences[str(group_name)] = seq

        # alias / explicit modes (UI/robot_control_node 명령명 호환)
        # - horizontal: 일반 주행/기본 수평 자세 (hip yaw 0)
        # - vertical  : 장애물/수직 자세 전환 (hip yaw 90deg, posture1 시퀀스)
        # posture1: [hip0,tucked] -> [hip90,tucked]  (수평->수직)
        # posture2: [hip90,tucked] -> [hip0,tucked]  (수직->수평)
        if 'posture1' in sequences:
            sequences.setdefault('vertical', [list(p) for p in sequences['posture1']])
        if 'posture2' in sequences:
            sequences.setdefault('horizontal', [list(p) for p in sequences['posture2']])
        # UI 'Ascending' 버튼은 legacy에서 vertical 계열로 매핑되어 들어오므로
        # ascending 명령도 별도 지원(있으면 ascending_mode 사용)
        if 'ascending_mode' in sequences:
            sequences.setdefault('ascending', [list(p) for p in sequences['ascending_mode']])

        aliases = {
            'posture_1': 'posture1',
            'posture_2': 'posture2',
        }
        for alias, src in aliases.items():
            if src in sequences and alias not in sequences:
                sequences[alias] = [list(p) for p in sequences[src]]

        # 최소 fallback (poses.yaml 누락 시에도 동작)
        sequences.setdefault('stand', [[0.0, -150.0, -110.0, 0.0, 150.0, 110.0, 0.0, 150.0, 110.0, 0.0, -150.0, -110.0]])
        sequences.setdefault('land',  [list(self._default_leg_positions)])
        # fallback: posture yaml이 없을 때 horizontal/vertical 최소 동작
        sequences.setdefault('vertical', [[-90.0, -45.42325122, -84.89565931,
                                            90.0,  45.42325122,  84.89565931,
                                            90.0,  45.42325122,  84.89565931,
                                           -90.0, -45.42325122, -84.89565931]])
        sequences.setdefault('horizontal', [[0.0, -45.42325122, -84.89565931,
                                             0.0,  45.42325122,  84.89565931,
                                             0.0,  45.42325122,  84.89565931,
                                             0.0, -45.42325122, -84.89565931]])
        # default: 현재 pose -> stand의 마지막 pose로 바로 이동 (yaml의 default는 무시)
        sequences['default'] = [list(sequences['stand'][-1])]
        return sequences

    def _get_pose_sequence(self, mode: str) -> list[list[float]]:
        mode = (mode or '').strip().lower()
        if not mode:
            return []
        seq = self._pose_sequences.get(mode)
        if seq:
            return [list(p) for p in seq]
        # legacy 명령명 일부 호환
        if mode in ('default_f',):
            return [list(p) for p in self._pose_sequences.get('stand', [])]
        return []
    def _on_control_command(self, request: RobotCommand.Request, response: RobotCommand.Response):
        cmd = (request.command or '').strip().lower()
        if cmd in ('calibration', 'calibrate') and request.enable:
            # treat current angles as zero reference
            with self._lock:
                for n in self._motor_names + self._wheel_names:
                    if n in self._latest_states:
                        self._latest_states[n] = 0.0
                self._current_leg_positions = [0.0] * len(self._motor_names)
            self._publish_stop_commands()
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
            result.current_positions = list(self._current_leg_positions)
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
            self._publish_stop_commands()
            goal_handle.succeed()
            result.success = True
            result.message = 'Wheelleg stopped'
            result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
            with self._lock:
                result.current_positions = list(self._current_leg_positions)
            return result

        total_duration = max(float(goal.duration), 0.1)
        rate = max(self._rate, 1.0)
        dt = 1.0 / rate
        mode = (goal.mode or '').strip().lower()
        with self._lock:
            current = list(self._current_leg_positions)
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

        # publish desired poses (placeholder: same xyz for frames)
        final_target = sequence[-1]
        for idx, f in enumerate(self._leg_frames):
            base = idx * 3
            xyz = final_target[base:base+3] if len(final_target) >= base+3 else self._current_leg_xyz.get(f, [0.0,0.0,0.0])
            self._publish_point(self._leg_pose_des_pubs[f], xyz)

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
                    self._publish_stop_commands()
                    goal_handle.canceled()
                    result.success = False
                    result.message = 'Canceled by request'
                    result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
                    with self._lock:
                        result.current_positions = list(self._current_leg_positions)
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

                self._publish_joint_commands(cmd_positions, wheel_cmd)
                with self._lock:
                    self._current_leg_positions = list(cmd_positions)
                    for n, v in zip(self._motor_names, cmd_positions):
                        self._latest_states[n] = float(v)
                    for n, v in zip(self._wheel_names, wheel_cmd):
                        self._latest_states[n] = float(v)

                feedback.progress = float(global_alpha)
                feedback.remaining = [float(t - c) for t, c in zip(final_target, cmd_positions)]
                goal_handle.publish_feedback(feedback)
                # publish에 걸린 시간만큼 빼고 대기 (루프가 점점 늘어지지 않도록)
                next_tick += dt
                time.sleep(max(0.0, next_tick - time.monotonic()))

            # 다음 세그먼트 시작점은 현재 목표점
            current = list(target)

        # hold last commanded target, but always stop wheels on completion.
        hold = list(sequence[-1])
        hold_wheels = [0.0] * len(self._wheel_names)
        with self._lock:
            self._current_leg_positions = list(hold)
            for n, v in zip(self._motor_names, hold):
                self._latest_states[n] = float(v)
            for n in self._wheel_names:
                self._latest_states[n] = 0.0
        self._publish_joint_commands(hold, hold_wheels)
        goal_handle.succeed()
        result.success = True
        result.message = f'Wheelleg mode={goal.mode} done ({len(sequence)} poses)'
        result.elapsed_time = (self.get_clock().now() - start).nanoseconds / 1e9
        result.current_positions = list(self._current_leg_positions)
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

        self._publish_leg_poses()

    def _republish_last_command(self) -> None:
        # action이 없을 때도 마지막 목표를 유지해 RViz/Gazebo가 상태를 계속 받게 함
        with self._lock:
            leg = list(getattr(self, '_last_leg_cmd', [0.0] * len(self._motor_names)))
            wheel = list(getattr(self, '_last_wheel_cmd', [0.0] * len(self._wheel_names)))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self._motor_names) + list(self._wheel_names)
        js.position = leg + wheel
        js.velocity = [0.0] * len(self._motor_names) + wheel
        self._cmd_pub.publish(js)

    def _publish_stop_commands(self) -> None:
        with self._lock:
            positions = [float(self._latest_states.get(name, 0.0)) for name in self._motor_names]
        # _publish_joint_commands를 써야 _last_*_cmd도 갱신되어,
        # 재전송 타이머가 STOP 이전 명령을 다시 보내지 않음
        self._publish_joint_commands(positions, [0.0] * len(self._wheel_names))

        self.get_logger().info('Published STOP/HOLD commands for wheelleg motors.')

    def _publish_point(self, pub, xyz):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.point.x, msg.point.y, msg.point.z = [float(v) for v in xyz]
        pub.publish(msg)

    def _publish_leg_poses(self):
        # placeholder: expose joint-group positions as xyz for visibility/spec topics
        with self._lock:
            vals = list(self._current_leg_positions)
        for idx, f in enumerate(self._leg_frames):
            base = idx * 3
            xyz = vals[base:base+3] if len(vals) >= base+3 else [0.0,0.0,0.0]
            self._current_leg_xyz[f] = list(xyz)
            self._publish_point(self._leg_pose_pubs[f], xyz)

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