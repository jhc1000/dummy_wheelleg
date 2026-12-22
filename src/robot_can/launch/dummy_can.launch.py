"""Start dummy CAN motor nodes using the bundled wheelleg configuration."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    del context, args, kwargs
    config_path = os.path.join(
        get_package_share_directory('robot_can'),
        'config',
        'dummy_wheelleg_motor_config.yaml',
    )
    with open(config_path, encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file) or {}

    can_parameters = (config.get('robot_can_node') or {}).get('ros__parameters', {})
    nodes = []
    for group_name, group in (config.get('dummy_motors') or {}).items():
        motor_type = group.get('motor_type', group_name)
        for motor in group.get('motors', []):
            motor_id = int(motor['motor_id'])
            name = motor.get('name', f'{motor_type}_{motor_id}')
            nodes.append(Node(
                package='robot_can',
                executable='dummy_motor_node',
                name=f'dummy_{name}',
                output='screen',
                parameters=[{
                    'motor_type': motor_type,
                    'motor_id': motor_id,
                    'name': name,
                    'can_tx_topic': can_parameters.get('can_tx_topic', '/can/tx'),
                    'can_rx_topic': can_parameters.get('can_rx_topic', '/can/rx'),
                }],
            ))
    return nodes


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
