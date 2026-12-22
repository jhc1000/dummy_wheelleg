"""robot_monitoring_node

Spec-aligned monitoring:
- Motor states: /robot/motor_states (MotorStateArray) from robot_can_node ONLY
- Robot / leg poses: from control nodes (PoseStamped / PointStamped)
- Renders a self-refreshing HTML dashboard

NOTE: control 노드와 can 노드 사이에는 JointState(desired/can)를 쓰므로,
모니터링은 MotorStateArray만 구독한다.
"""
from __future__ import annotations

import webbrowser
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from robot_interfaces.msg import MotorStateArray


class RobotMonitoringNode(Node):
    def __init__(self) -> None:
        super().__init__('robot_monitoring_node')

        self.declare_parameter('motor_state_topic', '/robot/motor_states')  # MotorStateArray (can -> monitoring)
        self.declare_parameter('ascender_pose_topic', '/ascender/robot_pose')
        self.declare_parameter('output_html', '/tmp/opencode/robot_monitoring.html')
        self.declare_parameter('refresh_sec', 1.0)
        self.declare_parameter('open_browser', True)

        motor_topic = self.get_parameter('motor_state_topic').value
        self._motor_topic = motor_topic
        asc_pose_topic = self.get_parameter('ascender_pose_topic').value
        self._output = Path(self.get_parameter('output_html').value)
        self._refresh = float(self.get_parameter('refresh_sec').value)
        self._open_browser = bool(self.get_parameter('open_browser').value)

        self._motor_states = None
        self._asc_pose = None
        self._leg_poses = {}

        self.create_subscription(MotorStateArray, motor_topic, self._on_motor_states, 10)
        self.create_subscription(PoseStamped, asc_pose_topic, self._on_asc_pose, 10)
        for f in ('LF', 'RF', 'LR', 'RR'):
            self.create_subscription(PointStamped, f'/wheelleg/{f}_leg_pose', lambda msg, ff=f: self._on_leg_pose(ff, msg), 10)

        self.create_timer(self._refresh, self._render)
        self.get_logger().info(f"Monitoring node started. output={self._output}")

        if self._open_browser:
            self._render()
            try:
                webbrowser.open(self._output.resolve().as_uri())
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'Failed to open browser: {exc}')

    def _on_motor_states(self, msg: MotorStateArray) -> None:
        self._motor_states = msg

    def _on_asc_pose(self, msg: PoseStamped) -> None:
        self._asc_pose = msg

    def _on_leg_pose(self, frame: str, msg: PointStamped) -> None:
        self._leg_poses[frame] = msg

    def _render(self) -> None:
        self._output.parent.mkdir(parents=True, exist_ok=True)
        rows = []
        if self._motor_states is not None:
            for m in self._motor_states.motors:
                rows.append(
                    f"<tr><td>{m.name}</td><td>{m.can_id}</td><td>{m.position:.2f}</td>"
                    f"<td>{m.velocity:.2f}</td><td>{m.temperature:.1f}</td>"
                    f"<td>{m.error_code}</td><td>{'yes' if m.online else 'no'}</td></tr>"
                )
        if not rows:
            rows.append('<tr><td colspan="7">No motor state received yet...</td></tr>')

        pose_txt = 'no pose'
        if self._asc_pose is not None:
            p = self._asc_pose.pose.position
            pose_txt = f"x={p.x:.3f}, y={p.y:.3f}, z={p.z:.3f}"

        leg_rows = []
        for f in ('LF', 'RF', 'LR', 'RR'):
            msg = self._leg_poses.get(f)
            if msg is None:
                leg_rows.append(f'<tr><td>{f}</td><td colspan="3">no data</td></tr>')
            else:
                p = msg.point
                leg_rows.append(f'<tr><td>{f}</td><td>{p.x:.3f}</td><td>{p.y:.3f}</td><td>{p.z:.3f}</td></tr>')

        html = f"""<!doctype html>
<html><head>
  <meta charset='utf-8'/>
  <meta http-equiv='refresh' content='{max(self._refresh,0.5):.1f}'/>
  <title>Robot Monitoring</title>
  <style>
    body {{ font-family: sans-serif; margin: 16px; }}
    table {{ border-collapse: collapse; width: 100%; margin-bottom: 16px; }}
    th, td {{ border: 1px solid #ccc; padding: 6px 8px; text-align: left; }}
    th {{ background: #f5f5f5; }}
  </style>
</head>
<body>
  <h2>Robot Monitoring</h2>
  <p>Motor topic: <code>{self._motor_topic}</code> (auto refresh {self._refresh:.1f}s)</p>
  <h3>Ascender Pose</h3>
  <p>{pose_txt}</p>
  <h3>Wheelleg Leg Poses (base_link)</h3>
  <table>
    <thead><tr><th>Leg</th><th>X</th><th>Y</th><th>Z</th></tr></thead>
    <tbody>{''.join(leg_rows)}</tbody>
  </table>
  <h3>Motor States</h3>
  <table>
    <thead><tr><th>Name</th><th>CAN ID</th><th>Pos</th><th>Vel</th><th>Temp</th><th>Effort/Error</th><th>Online</th></tr></thead>
    <tbody>{''.join(rows)}</tbody>
  </table>
</body></html>"""
        self._output.write_text(html, encoding='utf-8')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotMonitoringNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
