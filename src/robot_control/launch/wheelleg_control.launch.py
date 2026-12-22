"""Start the command and wheelleg action control nodes together."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    control_config = LaunchConfiguration('control_config')
    default_config = PathJoinSubstitution([
        FindPackageShare('robot_control'), 'config', 'wheelleg_control.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'control_config',
            default_value=default_config,
            description='Path to the wheelleg control parameters.',
        ),
        Node(
            package='robot_control',
            executable='robot_control_node',
            name='robot_control_node',
            output='screen',
            parameters=[control_config],
        ),
        Node(
            package='robot_control',
            executable='wheelleg_control_node',
            name='wheelleg_control_node',
            output='screen',
            parameters=[control_config],
        ),
    ])
