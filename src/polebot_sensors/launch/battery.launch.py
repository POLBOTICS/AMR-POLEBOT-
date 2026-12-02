#!/usr/bin/env python3
"""
Standalone launch file for Peacefair PZEM-017 DC Battery Monitor (RS485 Modbus-RTU).
Usage:
  ros2 launch polebot_sensors battery.launch.py
  ros2 launch polebot_sensors battery.launch.py serial_port:=/dev/ttyUSB0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    params_file = PathJoinSubstitution([
        FindPackageShare('polebot_sensors'),
        'config',
        'pzem017_params.yaml',
    ])

    battery_node = Node(
        package='polebot_sensors',
        executable='pzem017_battery_node.py',
        name='pzem017_battery_node',
        output='screen',
        parameters=[
            params_file,
            {'serial_port': serial_port},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/pzem017',
            description='RS485 serial device path for Peacefair PZEM-017 (falls back to /dev/ttyUSB0)',
        ),
        battery_node,
    ])
