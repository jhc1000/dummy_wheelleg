"""Spec/control-node bridge for dummy_wheelleg Gazebo Sim.

Use with:
  1) ros2 launch robot_gazebo dummy_wheelleg_gz_sim.launch.py
  2) ros2 launch robot_control dummy_wheelleg_gazebo_control.launch.py

Runs wheelleg control nodes (no ascender) and bridges
/wheelleg/joint_states_desired -> gz_ros2_control controllers.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration('use_sim_time')
    config = LaunchConfiguration('control_config')
    default_config = PathJoinSubstitution([
        FindPackageShare('robot_control'), 'config', 'wheelleg_control.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('control_config', default_value=default_config),

        # robot_control_node: UI/명령 서비스 + wheelleg action client
        Node(
            package='robot_control', executable='robot_control_node',
            name='robot_control_node', output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}],
        ),
        # wheelleg_control_node: MoveLegs action server + /wheelleg/joint_states_desired publish
        Node(
            package='robot_control', executable='wheelleg_control_node',
            name='wheelleg_control_node', output='screen',
            parameters=[config, {
                'use_sim_time': use_sim_time,
                # /joint_states는 rad/URDF joint 이름이라 wheelleg_control_node 내부(deg, wheelleg_q*)와 단위가 다름.
                # Gazebo 브리지는 desired 명령 토픽만 사용하므로 여기서는 spec can-state 토픽을 유지.
                'joint_states_can_topic': '/wheelleg/joint_states_can',
            }],
        ),
        # spec desired JointState -> gz_ros2_control command topics
        Node(
            package='robot_control', executable='gazebo_bridge_node',
            name='gazebo_bridge_node', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'spec_leg_topic': '/wheelleg/joint_states_desired',
                # legacy 실제 publish명(/wheelleg/joint_state_desired, singular) 호환
                'legacy_leg_topic': '/wheelleg/joint_state_desired',
                'legacy_wheel_state_topic': 'wheel_joint_state_desired',
                'gz_leg_topic': '/leg_position_controller/commands',
                'gz_wheel_topic': '/wheel_velocity_controller/commands',
            }],
        ),
    ])
