from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    package_data={package_name + '.WheellegController': ['poses.yaml']},
    include_package_data=True,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chan',
    maintainer_email='wngudcks100@gmail.com',
    description='Wheelleg control nodes for dummy deployment',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'robot_control_node = robot_control.robot_control_node:main',
        'wheelleg_control_node = robot_control.wheelleg_control_node:main',
        'robot_control_node_can = robot_control.robot_control_node_can:main',
        'wheelleg_control_node_can = robot_control.wheelleg_control_node_can:main',
        'gazebo_bridge_node = robot_control.gazebo_bridge_node:main',
    ]},
)
