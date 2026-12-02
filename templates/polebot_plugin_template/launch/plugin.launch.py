#!/usr/bin/env python3
"""Standard launch entrypoint for an AMR-POLEBOT modular plugin package."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    max_linear_vel = LaunchConfiguration('max_linear_vel')
    max_angular_vel = LaunchConfiguration('max_angular_vel')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.15'),
        DeclareLaunchArgument('max_angular_vel', default_value='0.25'),
        Node(
            package='polebot_plugin_template',
            executable='template_controller_node',
            name='template_controller_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'max_linear_vel': max_linear_vel,
                'max_angular_vel': max_angular_vel,
            }],
        ),
    ])
