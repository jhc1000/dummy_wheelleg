"""Gazebo Sim (gz / ros_gz_sim) launch for DUMMY wheelleg robot (no proprietary meshes).

기존 wheelleg_gz_sim.launch.py와 동일한 구조/토픽/컨트롤러를 사용하되,
시각화에 실제 STL 메시 대신 단순 도형(dummy_wheelleg_gz_sim.urdf.xacro)을 사용한다.
조인트 이름/순서/인터페이스는 기존과 동일하므로 wheelleg_gazebo_control.launch.py와 그대로 연동된다.
"""

from __future__ import annotations

import os
import shutil

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_gazebo = get_package_share_directory('robot_gazebo')
    pkg_desc = get_package_share_directory('robot_description')

    missing = []
    for pkg in ('ros_gz_sim', 'ros_gz_bridge', 'gz_ros2_control'):
        try:
            get_package_share_directory(pkg)
        except PackageNotFoundError:
            missing.append(pkg)
    if missing:
        raise RuntimeError(
            "Missing Gazebo Sim/ROS-GZ packages: "
            + ", ".join(missing)
            + "\nInstall: sudo apt install ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control ros-jazzy-xacro"
        )

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'wheelleg_empty_gz.world')
    default_controllers = os.path.join(pkg_gazebo, 'config', 'wheelleg_gz_ros2_control.yaml')
    default_xacro = os.path.join(pkg_desc, 'urdf', 'dummy_wheelleg_gz_sim.urdf.xacro')
    # dummy URDF fallback (no ros2_control wiring, but also no meshes)
    default_urdf = os.path.join(pkg_desc, 'urdf', 'dummy_wheelleg.urdf')

    world = LaunchConfiguration('world')
    controllers_yaml = LaunchConfiguration('controllers_yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    entity_name = LaunchConfiguration('entity_name')

    if shutil.which('xacro'):
        robot_description_cmd = Command([
            'xacro', ' ', default_xacro,
            ' ', 'controllers_yaml:=', controllers_yaml,
        ])
    else:
        # xacro가 없으면 메시 없는 dummy URDF로만 표시(ros2_control 미연결).
        robot_description_cmd = Command(['cat', ' ', default_urdf])

    robot_description = {'robot_description': ParameterValue(robot_description_cmd, value_type=str)}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', entity_name,
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    jsb_spawner = TimerAction(
        period=5.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            parameters=[{'use_sim_time': use_sim_time}],
        )]
    )

    leg_spawner = TimerAction(
        period=6.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['leg_position_controller', '--controller-manager', '/controller_manager'],
            parameters=[{'use_sim_time': use_sim_time}],
        )]
    )

    wheel_spawner = TimerAction(
        period=7.0,
        actions=[Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=['wheel_velocity_controller', '--controller-manager', '/controller_manager'],
            parameters=[{'use_sim_time': use_sim_time}],
        )]
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world, description='SDF world file for gz sim'),
        DeclareLaunchArgument('controllers_yaml', default_value=default_controllers, description='ros2_control controllers yaml'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('entity_name', default_value='wheelleg'),
        DeclareLaunchArgument('x', default_value='1.0', description='spawn x [m]'),
        DeclareLaunchArgument('y', default_value='2.0', description='spawn y [m]'),
        DeclareLaunchArgument('z', default_value='1.5', description='spawn z [m]'),
        DeclareLaunchArgument('yaw', default_value='1.57', description='spawn yaw [rad]'),
        robot_state_publisher,
        gz_sim,
        bridge,
        spawn,
        jsb_spawner,
        leg_spawner,
        wheel_spawner,
    ])