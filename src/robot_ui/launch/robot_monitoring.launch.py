"""Launch robot_monitoring_node and open HTML dashboard.

Doc2 #6:
- robot_monitoring_node subscribes to motor states and control status.
- Launching this should open an HTML monitoring view.

TODO (you fill in):
- If you use rosbridge/web_video_server, add those nodes here.
- If you generate static HTML, robot_monitoring_node will write/open it.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='robot_ui',
            executable='robot_monitoring_node',
            name='robot_monitoring_node',
            output='screen',
            parameters=[{
                # TODO: adjust output path / browser option as needed.
                'motor_state_topic': '/robot/motor_states',
                'output_html': '/tmp/opencode/robot_monitoring.html',
                'refresh_sec': 1.0,
                'open_browser': True,
            }],
        ),
    ])
