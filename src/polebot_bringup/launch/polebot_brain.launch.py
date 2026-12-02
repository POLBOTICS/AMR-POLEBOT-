#!/usr/bin/env python3
"""
AMR-POLEBOT Core Brain — Unified Entry Point (v1.0.0)

Usage:
  # Physical robot mode (Web Command Center + PZEM-017 Battery + Safety Supervisor):
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware

  # Physical robot with automatic motor driver startup:
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware auto_start_motor:=true

  # Simulation mode (Gazebo Harmonic + SLAM Toolbox + RViz2 + Web Command Center):
  ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    auto_start_motor = LaunchConfiguration('auto_start_motor')
    launch_battery = LaunchConfiguration('launch_battery')
    launch_rviz = LaunchConfiguration('launch_rviz')
    enable_battery_cutoff = LaunchConfiguration('enable_battery_cutoff')

    is_hardware = PythonExpression(["'", mode, "' == 'hardware'"])
    is_sim = PythonExpression(["'", mode, "' == 'sim'"])
    start_motor_cond = PythonExpression([
        "'", mode, "' == 'hardware' and '", auto_start_motor, "' == 'true'"
    ])

    safety_params = PathJoinSubstitution([
        FindPackageShare('polebot_bringup'),
        'config',
        'safety_supervisor_params.yaml',
    ])

    # 1. Hardware Mode: Web Command Center + PZEM-017 Battery Monitor
    hw_web_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_web_interface'),
                'launch',
                'web_interface.launch.py',
            ])
        ]),
        launch_arguments={'launch_battery': launch_battery}.items(),
        condition=IfCondition(is_hardware),
    )

    # Optional unattended motor bringup in hardware mode
    hw_motor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_bringup'),
                'launch',
                'polebot_motor.launch.py',
            ])
        ]),
        launch_arguments={'auto_enable': 'true'}.items(),
        condition=IfCondition(start_motor_cond),
    )

    # 2. Simulation Mode: Full Gazebo Harmonic + SLAM + RViz2 + Web Command Center
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_simulation'),
                'launch',
                'sim_gazebo.launch.py',
            ])
        ]),
        launch_arguments={'launch_rviz': launch_rviz}.items(),
        condition=IfCondition(is_sim),
    )

    # 3. Safety Supervisor (active in hardware mode; cutoff disabled automatically in sim)
    safety_node = Node(
        package='polebot_bringup',
        executable='safety_supervisor_node.py',
        name='safety_supervisor_node',
        output='screen',
        parameters=[
            safety_params,
            {
                'enable_battery_cutoff': PythonExpression([
                    "'", mode, "' == 'hardware' and '", enable_battery_cutoff, "' == 'true'"
                ]),
            },
        ],
    )

    # 4. Automatic Hardware Discovery Node (hardware mode only; publishes /hardware/status)
    hw_discovery_node = Node(
        package='polebot_bringup',
        executable='hardware_discovery_node.py',
        name='hardware_discovery_node',
        output='screen',
        parameters=[{
            'scan_period_sec': 10.0,
            'probe_modbus_in_node': False,
        }],
        condition=IfCondition(is_hardware),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='hardware',
            description='Operating mode: hardware | sim',
        ),
        DeclareLaunchArgument(
            'auto_start_motor',
            default_value='false',
            description='Automatically start TongYi CANopen motor driver in hardware mode',
        ),
        DeclareLaunchArgument(
            'launch_battery',
            default_value='true',
            description='Launch PZEM-017 RS485 battery monitor in hardware mode',
        ),
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='true',
            description='Launch RViz2 in simulation mode',
        ),
        DeclareLaunchArgument(
            'enable_battery_cutoff',
            default_value='true',
            description='Enable automatic zero-velocity cutoff on sustained critical low battery',
        ),
        hw_web_launch,
        hw_motor_launch,
        sim_launch,
        safety_node,
        hw_discovery_node,
    ])
