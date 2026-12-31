"""Validate the CAN bridge's per-motor status before using JointState."""

import time


class WheellegFeedbackHealth:
    def __init__(self, motor_names, timeout):
        self._motor_names = tuple(motor_names)
        self._timeout = timeout
        self._motors = {}
        self._received_at = None

    def update(self, msg):
        self._motors = {
            motor.name: (motor.online, motor.error_code,
                         motor.header.stamp.sec * 1_000_000_000 + motor.header.stamp.nanosec)
            for motor in msg.motors if motor.name in self._motor_names
        }
        self._received_at = time.monotonic()

    def valid(self, now_ns):
        if self._received_at is None or time.monotonic() - self._received_at > self._timeout:
            return False
        limit_ns = self._timeout * 1_000_000_000
        for name in self._motor_names:
            state = self._motors.get(name)
            if state is None:
                return False
            online, error, stamp = state
            if not online or error or stamp <= 0 or not 0 <= now_ns - stamp <= limit_ns:
                return False
        return True
