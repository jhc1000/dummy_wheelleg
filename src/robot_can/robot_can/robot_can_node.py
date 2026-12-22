"""robot_can_node (spec: robot_node_interfaces_component.md)

Bridge between CAN frames (/can/tx, /can/rx) and ROS 2 control topics.

Interfaces:
- Sub  /ascender/joint_states_desired, /wheelleg/joint_states_desired (JointState)
      -> encode to CAN frames -> Pub /can/tx
- Sub  /can/rx (CanFrame from dummy motors / real CAN)
      -> Pub /ascender/joint_states_can, /wheelleg/joint_states_can (JointState)
      -> Pub /robot/motor_states (MotorStateArray, robot_monitoring_node 전용)
- Srv  /can_node_command (activation / calibration / stop)

NOTE: control 노드와는 JointState(desired/can)로만 연결한다. MotorCommandArray는 사용하지 않는다.
"""
from __future__ import annotations

from typing import Dict, List

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import JointState
from robot_interfaces.msg import CanFrame, MotorState, MotorStateArray
from robot_interfaces.srv import RobotCommand
from .motor_codec import CMD_ACTIVATE, CMD_CALIBRATE, CMD_STOP
from .motor_codec import make_spec, encode_command, decode_state, encode_command as _encode  # noqa: F401


class RobotCanNode(Node):
    def __init__(self) -> None:
        super().__init__('robot_can_node')

        # -----------------------------
        # Parameters
        # -----------------------------
        # Spec-aligned defaults (doc: robot_node_interfaces_component.md)
        # - /can/tx, /can/rx : CAN frame bus (dummy <-> robot_can)
        # - /<ns>/joint_states_can : motor states (sensor_msgs/JointState)
        # - /<ns>/joint_states_desired : desired joint commands (sensor_msgs/JointState)
        # - /robot/motor_states : MotorStateArray (monitoring 전용)
        self.declare_parameter('robot_type', 'wheelleg_ascender')
        self.declare_parameter('can_tx_topic', '/can/tx')
        self.declare_parameter('can_rx_topic', '/can/rx')
        self.declare_parameter('motor_state_topic', '/robot/motor_states')    # monitoring
        self.declare_parameter('command_service_name', '/robot_can/command')    # legacy alias
        self.declare_parameter('can_node_command_service', '/can_node_command') # spec
        self.declare_parameter('publish_rate_hz', 50.0)

        self._robot_type = self.get_parameter('robot_type').value
        can_tx_topic = self.get_parameter('can_tx_topic').value
        can_rx_topic = self.get_parameter('can_rx_topic').value
        motor_state_topic = self.get_parameter('motor_state_topic').value
        service_name = self.get_parameter('command_service_name').value
        can_node_command_service = self.get_parameter('can_node_command_service').value

        # Motor registry (single source of truth for ID/layout mapping).
        self._specs = self._build_specs(self._robot_type)
        self._by_name: Dict[str, object] = {s.name: s for s in self._specs}
        self._by_state_id: Dict[int, object] = {s.state_id: s for s in self._specs}
        self._states: Dict[str, MotorState] = {}

        # Target enable flags (spec: can_node_command controls whether CAN is sent per target).
        # Default True so legacy command topics keep working without an explicit activation call.
        self._enabled = {'ascender': True, 'wheelleg': True, 'wheel': True}

        # -----------------------------
        # ROS interfaces
        # -----------------------------
        # Spec command path: /<ns>/joint_states_desired (JointState)
        self.create_subscription(JointState, '/ascender/joint_states_desired', self._on_ascender_desired, 20)
        self.create_subscription(JointState, '/wheelleg/joint_states_desired', self._on_wheelleg_desired, 20)
        # Legacy command topic names (기존 컨트롤러 호환)
        self.create_subscription(JointState, 'ascender_joint_state_desired', self._on_ascender_desired, 20)
        self.create_subscription(JointState, 'wheelleg_joint_state_desired', self._on_wheelleg_desired, 20)

        # CAN bus topics (spec): /can/rx from dummy motors, /can/tx to dummy motors
        self.create_subscription(CanFrame, can_rx_topic, self._on_can_frame, 200)
        self._can_pub = self.create_publisher(CanFrame, can_tx_topic, 50)

        # MotorStateArray: robot_monitoring_node 전용 상태 토픽
        self._state_pub = self.create_publisher(MotorStateArray, motor_state_topic, 20)
        # Spec state topics (sensor_msgs/JointState) split by namespace
        self._asc_state_pub = self.create_publisher(JointState, '/ascender/joint_states_can', 20)
        self._wleg_state_pub = self.create_publisher(JointState, '/wheelleg/joint_states_can', 20)

        # Service for calibration/activation (legacy + spec name)
        self.create_service(RobotCommand, service_name, self._on_robot_command)
        if can_node_command_service != service_name:
            self.create_service(RobotCommand, can_node_command_service, self._on_robot_command)

        rate = float(self.get_parameter('publish_rate_hz').value)
        self.create_timer(1.0 / max(rate, 1.0), self._publish_states)

        self.get_logger().info(
            f"robot_can_node started (robot_type={self._robot_type}, motors={len(self._specs)})"
        )

    def _build_specs(self, robot_type: str) -> List:
        """Define motor list per robot type.

        Names/IDs are centralized in motor_codec/config. Wheel-leg joint count is
        parameterized (default 12) to avoid breaking existing setups.
        """
        # allow override; spec examples use 12 joints in this repo
        self.declare_parameter('wheelleg_joint_count', 12)
        n_wheelleg = int(self.get_parameter('wheelleg_joint_count').value)
        specs = []
        if robot_type in ('wheelleg_ascender', 'wheelleg', 'full'):
            for i in range(n_wheelleg):
                specs.append(make_spec('wheelleg_joint', i, f'wheelleg_q{i+1}'))
            for i, name in enumerate(['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']):
                specs.append(make_spec('wheel', i, name))
        if robot_type in ('wheelleg_ascender', 'ascender', 'full'):
            for i in range(2):
                specs.append(make_spec('ascender', i, f'ascender_q{21+i}'))
        if not specs:
            self.get_logger().warn(f"Unknown robot_type '{robot_type}', defaulting to ascender(2)")
            for i in range(2):
                specs.append(make_spec('ascender', i, f'ascender_q{21+i}'))
        return specs

    # ------------------------------------------------------------------
    # Command path (control -> CAN)
    # ------------------------------------------------------------------
    def _on_ascender_desired(self, msg: JointState) -> None:
        """Spec: /ascender/joint_states_desired -> CAN frames for ascender motors."""
        if not self._enabled.get('ascender', True):
            return
        # name mapping: accept ascender_q21/q22 or ascender_left/right_joint
        name_map = {
            'ascender_left_joint': 'ascender_q21',
            'ascender_right_joint': 'ascender_q22',
            'q21': 'ascender_q21',
            'q22': 'ascender_q22',
        }
        for i, name in enumerate(msg.name):
            motor_name = name_map.get(name, name)
            spec = self._by_name.get(motor_name)
            if spec is None or spec.motor_type != 'ascender':
                continue
            pos = float(msg.position[i]) if i < len(msg.position) else 0.0
            vel = float(msg.velocity[i]) if i < len(msg.velocity) else 0.0
            eff = float(msg.effort[i]) if i < len(msg.effort) else 0.0
            self._send_set(spec, pos, vel, eff)

    def _on_wheelleg_desired(self, msg: JointState) -> None:
        """Spec: /wheelleg/joint_states_desired -> CAN frames for wheelleg/wheel motors."""
        # joint name -> (motor_name) mapping for legacy controller names
        leg_map = {
            'LF_hr_joint': 'wheelleg_q1', 'LF_hp2_joint': 'wheelleg_q2', 'LF_k_joint': 'wheelleg_q3',
            'RF_hr_joint': 'wheelleg_q4', 'RF_hp2_joint': 'wheelleg_q5', 'RF_k_joint': 'wheelleg_q6',
            'LR_hr_joint': 'wheelleg_q7', 'LR_hp2_joint': 'wheelleg_q8', 'LR_k_joint': 'wheelleg_q9',
            'RR_hr_joint': 'wheelleg_q10', 'RR_hp2_joint': 'wheelleg_q11', 'RR_k_joint': 'wheelleg_q12',
        }
        wheel_map = {
            'LF_w_joint': 'wheel_fl', 'RF_w_joint': 'wheel_fr',
            'LR_w_joint': 'wheel_rl', 'RR_w_joint': 'wheel_rr',
        }
        for i, name in enumerate(msg.name):
            motor_name = leg_map.get(name, wheel_map.get(name, name))
            spec = self._by_name.get(motor_name)
            if spec is None:
                continue
            if not self._is_target_enabled(spec.motor_type):
                continue
            pos = float(msg.position[i]) if i < len(msg.position) else 0.0
            vel = float(msg.velocity[i]) if i < len(msg.velocity) else 0.0
            eff = float(msg.effort[i]) if i < len(msg.effort) else 0.0
            self._send_set(spec, pos, vel, eff)

    def _is_target_enabled(self, motor_type: str) -> bool:
        if motor_type == 'ascender':
            return self._enabled.get('ascender', True)
        if motor_type == 'wheel':
            return self._enabled.get('wheel', True)
        return self._enabled.get('wheelleg', True)

    def _send_set(self, spec, position: float, velocity: float, effort: float) -> None:
        frame = CanFrame()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.id = int(spec.cmd_id)
        frame.is_extended = False
        frame.data = encode_command(float(position), float(velocity), float(effort))
        self._can_pub.publish(frame)

    def _send_control(self, spec, cmd_code: int) -> None:
        frame = CanFrame()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.id = int(spec.cmd_id)
        frame.is_extended = False
        frame.data = encode_command(0.0, 0.0, 0.0, cmd=cmd_code)
        self._can_pub.publish(frame)

    # ------------------------------------------------------------------
    # State path (CAN -> control/monitoring)
    # ------------------------------------------------------------------
    def _on_can_frame(self, msg: CanFrame) -> None:
        """Decode CAN state frame and cache as MotorState."""
        spec = self._by_state_id.get(int(msg.id))
        if spec is None:
            return
        try:
            decoded = decode_state(bytes(msg.data))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Failed to decode CAN frame id=0x{int(msg.id):X}: {exc}")
            return
        st = MotorState()
        st.header.stamp = msg.header.stamp
        st.name = spec.name
        st.can_id = int(msg.id)
        st.position = float(decoded['position'])
        st.velocity = float(decoded['velocity'])
        st.effort = 0.0
        st.temperature = float(decoded['temperature'])
        st.error_code = int(decoded['error_code'])
        st.online = bool(decoded['online'])
        self._states[spec.name] = st

    def _publish_states(self) -> None:
        """Publish aggregated motor states (legacy + spec JointState topics)."""
        now = self.get_clock().now().to_msg()
        out = MotorStateArray()
        out.header.stamp = now

        asc_js = JointState()
        asc_js.header.stamp = now
        wleg_js = JointState()
        wleg_js.header.stamp = now

        for spec in self._specs:
            st = self._states.get(spec.name)
            if st is None:
                st = MotorState()
                st.header.stamp = now
                st.name = spec.name
                st.can_id = spec.state_id
                st.online = False
            out.motors.append(st)

            # spec topics: split by namespace/type
            if spec.motor_type == 'ascender':
                asc_js.name.append(spec.name)
                asc_js.position.append(float(st.position))
                asc_js.velocity.append(float(st.velocity))
                asc_js.effort.append(float(st.effort))
            elif spec.motor_type in ('wheelleg_joint', 'wheel'):
                wleg_js.name.append(spec.name)
                wleg_js.position.append(float(st.position))
                wleg_js.velocity.append(float(st.velocity))
                wleg_js.effort.append(float(st.effort))

        self._state_pub.publish(out)
        self._asc_state_pub.publish(asc_js)
        self._wleg_state_pub.publish(wleg_js)

    # ------------------------------------------------------------------
    # Service (calibration / activation)
    # ------------------------------------------------------------------
    def _target_specs(self, target: str):
        t = (target or '').strip().lower()
        if t in ('', 'all', 'robot'):
            return list(self._specs)
        if t == 'ascender':
            return [s for s in self._specs if s.motor_type == 'ascender']
        if t == 'wheelleg':
            return [s for s in self._specs if s.motor_type == 'wheelleg_joint']
        if t == 'wheel':
            return [s for s in self._specs if s.motor_type == 'wheel']
        # specific motor name
        s = self._by_name.get(target)
        return [s] if s else []

    def _on_robot_command(self, request: RobotCommand.Request, response: RobotCommand.Response):
        """Handle spec commands: activation / calibration / stop."""
        cmd = (request.command or '').strip().lower()
        target = (request.target or '').strip().lower()
        enable = bool(request.enable)
        self.get_logger().info(f"RobotCommand: cmd={cmd} target={target} enable={enable}")

        specs = self._target_specs(target)
        if not specs and cmd not in ('mode',):  # mode not handled here
            response.success = False
            response.message = f"unknown target: {request.target}"
            return response

        # activation: enable/disable CAN TX per target (spec)
        if cmd in ('activation', 'activate'):
            if target in ('ascender', 'wheelleg', 'wheel'):
                self._enabled[target] = enable
            elif target in ('', 'all', 'robot'):
                for k in ('ascender', 'wheelleg', 'wheel'):
                    self._enabled[k] = enable
            else:
                # specific motor: treat as enable flag no-op but still send ACTIVATE
                pass
            for s in specs:
                self._send_control(s, CMD_ACTIVATE if enable else CMD_STOP)
            response.success = True
            response.message = f"activation {'on' if enable else 'off'} for {target or 'all'}"
            return response

        # calibration: zero current angle as initial
        if cmd in ('calibration', 'calibrate'):
            if enable:
                for s in specs:
                    self._send_control(s, CMD_CALIBRATE)
            response.success = True
            response.message = f"calibration {'sent' if enable else 'ignored'} for {target or 'all'}"
            return response

        # stop: hold current angle (publish/command current)
        if cmd == 'stop':
            if enable:
                for s in specs:
                    st = self._states.get(s.name)
                    pos = float(st.position) if st else 0.0
                    # send hold position
                    self._send_set(s, pos, 0.0, 0.0)
                    self._send_control(s, CMD_STOP)
            response.success = True
            response.message = f"stop {'sent' if enable else 'ignored'} for {target or 'all'}"
            return response

        # legacy/default
        response.success = True
        response.message = f"accepted: {request.command} {request.target}"
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotCanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
