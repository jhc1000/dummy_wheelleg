"""Dummy motor node.

Simulates a single motor that:
- subscribes to CAN command frames on /can/tx
- filters frames by its own CAN command ID (derived from motor_type + motor_id)
- updates an internal motor state (position/velocity) and adds small noise
- publishes its state as a CAN frame on /can/rx

This lets robot_can_node be tested without real CAN/PCAN hardware.
"""
from __future__ import annotations

import random
from typing import Optional

import rclpy
from rclpy.node import Node

from robot_interfaces.msg import CanFrame
from .motor_codec import make_spec, encode_state, decode_command, CMD_STOP, CMD_CALIBRATE, CMD_ACTIVATE, CMD_SET


class DummyMotorNode(Node):
    def __init__(self) -> None:
        super().__init__('dummy_motor_node')

        # Parameters identify which motor this node simulates.
        self.declare_parameter('motor_type', 'wheelleg_joint')
        self.declare_parameter('motor_id', 0)
        self.declare_parameter('name', '')
        self.declare_parameter('can_tx_topic', '/can/tx')   # commands (bridge -> motors)
        self.declare_parameter('can_rx_topic', '/can/rx')   # states  (motors -> bridge)
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('noise_std_pos', 0.02)      # deg
        self.declare_parameter('noise_std_vel', 0.05)      # deg/s
        self.declare_parameter('noise_std_temp', 0.1)      # degC

        motor_type = self.get_parameter('motor_type').get_parameter_value().string_value
        motor_id = int(self.get_parameter('motor_id').value)
        name = self.get_parameter('name').get_parameter_value().string_value or f"{motor_type}_{motor_id}"
        self.spec = make_spec(motor_type, motor_id, name)

        self._can_tx_topic = self.get_parameter('can_tx_topic').value
        self._can_rx_topic = self.get_parameter('can_rx_topic').value
        self._noise_pos = float(self.get_parameter('noise_std_pos').value)
        self._noise_vel = float(self.get_parameter('noise_std_vel').value)
        self._noise_temp = float(self.get_parameter('noise_std_temp').value)

        # Internal simulated state.
        self._position = 0.0
        self._velocity = 0.0
        self._target_position = 0.0
        self._target_velocity = 0.0
        self._effort = 0.0
        self._temperature = 35.0
        self._error_code = 0
        self._online = True
        self._active = False
        self._last_cmd: Optional[dict] = None

        self.create_subscription(CanFrame, self._can_tx_topic, self._on_cmd, 50)
        self._pub = self.create_publisher(CanFrame, self._can_rx_topic, 50)

        rate = float(self.get_parameter('publish_rate_hz').value)
        self._dt = 1.0 / max(rate, 1.0)
        self.create_timer(self._dt, self._on_timer)

        self.get_logger().info(
            f"Dummy motor ready: name={self.spec.name} type={self.spec.motor_type} id={self.spec.motor_id} "
            f"cmd=0x{self.spec.cmd_id:X} state=0x{self.spec.state_id:X}"
        )

    def _on_cmd(self, msg: CanFrame) -> None:
        # Only react to frames addressed to this motor.
        if int(msg.id) != self.spec.cmd_id:
            return
        cmd = decode_command(bytes(msg.data))
        self._last_cmd = cmd
        code = int(cmd["cmd"])
        if code == CMD_ACTIVATE:
            self._active = True
        elif code == CMD_CALIBRATE:
            # Calibration: zero the simulated position and mark online.
            self._position = 0.0
            self._target_position = 0.0
            self._velocity = 0.0
            self._error_code = 0
        elif code == CMD_STOP:
            # Stop: hold current position.
            self._target_position = self._position
            self._target_velocity = 0.0
            self._velocity = 0.0
        elif code == CMD_SET:
            # Normal setpoint update.
            self._target_position = float(cmd["position"])
            self._target_velocity = float(cmd["velocity"])
            self._effort = float(cmd["effort"])
            if not self._active:
                # Auto-activate on first command to make bringup simple.
                self._active = True

    def _on_timer(self) -> None:
        # Simple first-order motion toward target when active; otherwise hold.
        if self._active:
            err = self._target_position - self._position
            # Move with a limited step; blend toward commanded velocity for realism.
            max_step = max(abs(self._target_velocity), 30.0) * self._dt
            step = max(min(err, max_step), -max_step)
            self._position += step
            self._velocity = (step / self._dt) if self._dt > 0 else 0.0
            # Temperature drifts slowly.
            self._temperature += random.gauss(0.0, self._noise_temp) * 0.1
            self._temperature = min(max(self._temperature, 25.0), 80.0)
        else:
            self._velocity = 0.0

        # Add measurement noise to the reported state.
        noisy_pos = self._position + random.gauss(0.0, self._noise_pos)
        noisy_vel = self._velocity + random.gauss(0.0, self._noise_vel)
        noisy_temp = self._temperature + random.gauss(0.0, self._noise_temp)

        frame = CanFrame()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.id = int(self.spec.state_id)
        frame.is_extended = False
        frame.data = encode_state(noisy_pos, noisy_vel, noisy_temp, self._error_code, self._online)
        self._pub.publish(frame)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DummyMotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
