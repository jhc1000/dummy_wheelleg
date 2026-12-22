import os

import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription


def generate_launch_description():
    # Dummy(메시 없는) URDF를 사용해 저작권 이슈가 있는 STL 메시 없이 RViz 시각화.
    # 기존 wheelleg_visualize.launch.py와 노드/토픽 구조는 동일하게 유지한다.
    urdf_file = os.path.join(get_package_share_directory('robot_description'), 'urdf', 'dummy_wheelleg.urdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    rsp = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': robot_desc}],
    )

    rviz_config_file = os.path.join(get_package_share_directory('robot_description'), 'rviz', 'monitoring.rviz')
    rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
    )

    static_tf = launch_ros.actions.Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        # arguments=['0', '0', '0', '0.707', '0', '0.707', '0', 'odom', 'base_link'],
        arguments=['0','0','0','0','0','0','1', 'odom', 'base_link'],
        output='log',
    )

    wheelleg_monitor = launch_ros.actions.Node(
        package='robot_description',
        executable='wheelleg_monitoring',
        name='wheelleg_monitor',
        output='screen',
    )

    return LaunchDescription([
        rsp,
        rviz,
        static_tf,
        wheelleg_monitor,
    ])
