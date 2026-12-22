"""Bridge legacy robot_control outputs to Gazebo Sim (gz_ros2_control) inputs.

Why needed:
- run_wheelleg_controller_obov publishes:
    wheelleg_joint_state_desired (JointState, 12 leg angles in DEGREES)
- run_wheel_controller publishes:
    wheel_joint_state_desired (JointState.velocity for 4 wheels)

Gazebo Sim launch (wheelleg_gz_sim.launch.py) expects:
    /leg_position_controller/commands  (Float64MultiArray, 12 leg positions [rad])
    /wheel_velocity_controller/commands (Float64MultiArray, 4 wheel velocities [rad/s])

IMPORTANT (angle conversion):
- wheelleg_monitoring.py (used by wheelleg_visualize.launch.py) converts degrees to
  radians and flips the sign of specific joints (indices 2, 4, 8, 10).
- This bridge applies the SAME conversion so Gazebo shows the same angles as RViz.
- The old /joint_position_controller/commands path had inconsistent signs
  (indices 2, 4, 8, 10), so it is no longer used for leg commands.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

# wheelleg_monitoring.py 기준: index 2(LF_k), 4(RF_hp2), 8(LR_k), 10(RR_hp2) 부호 반전
LEG_SIGN = [1.0, 1.0, -1.0, 1.0, -1.0, 1.0, 1.0, 1.0, -1.0, 1.0, -1.0, 1.0]


class GazeboBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('gazebo_bridge_node')

        # 입력: 레거시/스펙 제어 노드 출력(도 단위 JointState)
        # 기존 호환: /wheelleg/joint_state_desired(실제 legacy publish, singular) / wheel_joint_state_desired
        # 스펙: /wheelleg/joint_states_desired (name/velocity로 wheel 포함 가능)
        self.declare_parameter('legacy_leg_topic', '/wheelleg/joint_state_desired')
        self.declare_parameter('spec_leg_topic', '/wheelleg/joint_states_desired')
        self.declare_parameter('legacy_wheel_state_topic', 'wheel_joint_state_desired')

        # 출력: gz_ros2_control 컨트롤러 입력
        self.declare_parameter('gz_leg_topic', '/leg_position_controller/commands')
        self.declare_parameter('gz_wheel_topic', '/wheel_velocity_controller/commands')

        legacy_leg_topic = self.get_parameter('legacy_leg_topic').value
        spec_leg_topic = self.get_parameter('spec_leg_topic').value
        legacy_wheel_state_topic = self.get_parameter('legacy_wheel_state_topic').value
        gz_leg_topic = self.get_parameter('gz_leg_topic').value
        gz_wheel_topic = self.get_parameter('gz_wheel_topic').value

        self._leg_pub = self.create_publisher(Float64MultiArray, gz_leg_topic, 10)
        self._wheel_pub = self.create_publisher(Float64MultiArray, gz_wheel_topic, 10)

        self.create_subscription(JointState, legacy_leg_topic, self._on_legacy_leg_state, 10)
        self.create_subscription(JointState, spec_leg_topic, self._on_legacy_leg_state, 10)
        self.create_subscription(JointState, legacy_wheel_state_topic, self._on_legacy_wheel_state, 10)

        self.get_logger().info(
            'Gazebo bridge started (wheelleg_monitoring.py angle conversion applied)\n'
            f'  leg:   {legacy_leg_topic}, {spec_leg_topic} -> {gz_leg_topic}\n'
            f'  wheel: {legacy_wheel_state_topic} -> {gz_wheel_topic}'
        )

    def _on_legacy_leg_state(self, msg: JointState) -> None:
        """Convert degree joint angles to Gazebo command values (rad + sign fix).

        Mirrors robot_description/wheelleg_monitoring.py:
          deg -> rad, then flip sign for indices 2, 4, 8, 10.
        """
        if not msg.position:
            return

        # 이름이 있으면 이름 기준으로 정렬(순서 보장), 없으면 들어온 순서 사용
        order = [
            'LF_hr_joint', 'LF_hp2_joint', 'LF_k_joint',
            'RF_hr_joint', 'RF_hp2_joint', 'RF_k_joint',
            'LR_hr_joint', 'LR_hp2_joint', 'LR_k_joint',
            'RR_hr_joint', 'RR_hp2_joint', 'RR_k_joint',
        ]
        if msg.name:
            name_to_value = {name: value for name, value in zip(msg.name, msg.position)}
            if all(name in name_to_value for name in order):
                values = [float(name_to_value[name]) for name in order]
            else:
                values = [float(v) for v in msg.position[:12]]
        else:
            values = [float(v) for v in msg.position[:12]]

        if len(values) < 12:
            self.get_logger().warn(f'Legacy leg JointState has {len(values)} values (<12), ignoring')
            return

        # 도(deg) -> 라디안(rad) + 부호 보정 (wheelleg_monitoring.py와 동일)
        leg_rad = [
            math.radians(deg) * sign
            for deg, sign in zip(values[:12], LEG_SIGN)
        ]

        out = Float64MultiArray()
        out.data = leg_rad
        self._leg_pub.publish(out)

        # spec 토픽(/wheelleg/joint_states_desired)에 wheel 명령이 같이 실릴 수 있으므로 함께 브리지
        wheel_name_to_vel = {n: v for n, v in zip(msg.name, msg.velocity)}
        wheel_name_to_pos = {n: v for n, v in zip(msg.name, msg.position)}
        wheel_order = ['LF_w_joint', 'RF_w_joint', 'LR_w_joint', 'RR_w_joint']
        spec_wheel_order = ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']
        wheel_vals = None
        if all(n in wheel_name_to_vel for n in wheel_order):
            wheel_vals = [float(wheel_name_to_vel[n]) for n in wheel_order]
        elif all(n in wheel_name_to_vel for n in spec_wheel_order):
            wheel_vals = [float(wheel_name_to_vel[n]) for n in spec_wheel_order]
        elif all(n in wheel_name_to_pos for n in spec_wheel_order):
            # wheelleg_control_node 스켈레톤은 position 슬롯에 값을 넣을 수 있음
            wheel_vals = [float(wheel_name_to_pos[n]) for n in spec_wheel_order]
        if wheel_vals is not None:
            wout = Float64MultiArray()
            wout.data = wheel_vals
            self._wheel_pub.publish(wout)

    def _on_legacy_wheel_state(self, msg: JointState) -> None:
        # legacy: run_wheel_controller publishes desired wheel velocities in JointState.velocity
        # spec:   wheelleg_control_node may publish wheel_fl..wheel_rr in velocity or position slots
        name_to_vel = {name: vel for name, vel in zip(msg.name, msg.velocity)}
        name_to_pos = {name: pos for name, pos in zip(msg.name, msg.position)}
        order = ['LF_w_joint', 'RF_w_joint', 'LR_w_joint', 'RR_w_joint']
        spec_order = ['wheel_fl', 'wheel_fr', 'wheel_rl', 'wheel_rr']

        if msg.velocity and all(j in name_to_vel for j in order):
            values = [float(name_to_vel[j]) for j in order]
        elif msg.velocity and all(j in name_to_vel for j in spec_order):
            values = [float(name_to_vel[j]) for j in spec_order]
        elif msg.velocity:
            values = [float(v) for v in msg.velocity[:4]]
            if len(values) < 4:
                self.get_logger().warn('Wheel JointState.velocity has fewer than 4 values, ignoring')
                return
        elif msg.position and all(j in name_to_pos for j in spec_order):
            # spec JointState carries wheel velocities/commands in position fields
            values = [float(name_to_pos[j]) for j in spec_order]
        else:
            return

        out = Float64MultiArray()
        out.data = values
        self._wheel_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GazeboBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
