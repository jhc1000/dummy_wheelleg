from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_ui'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chan',
    maintainer_email='wngudcks100@gmail.com',
    description='Wheelleg operator UI and monitoring node',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'robot_ui_node = robot_ui.robot_ui_node:main',
        'robot_monitoring_node = robot_ui.robot_monitoring_node:main',
    ]},
)
