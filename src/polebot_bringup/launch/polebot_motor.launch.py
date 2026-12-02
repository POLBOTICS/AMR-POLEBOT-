"""
polebot_motor.launch.py
Launch file for POLEBOT motor control via tongyi_canopen_driver.

Usage:
  ros2 launch polebot_bringup polebot_motor.launch.py
  ros2 launch polebot_bringup polebot_motor.launch.py can_interface:=can1
  ros2 launch polebot_bringup polebot_motor.launch.py auto_enable:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # =================== Arguments ===================
    can_interface  = LaunchConfiguration('can_interface')
    auto_enable    = LaunchConfiguration('auto_enable')
    use_sim_time   = LaunchConfiguration('use_sim_time')
    use_fmr_gate   = LaunchConfiguration('use_fmr_gate')
    config_file    = LaunchConfiguration('config_file')

    declare_can_interface = DeclareLaunchArgument(
        'can_interface', default_value='can0',
        description='SocketCAN interface name (can0, can1, etc.)')

    declare_auto_enable = DeclareLaunchArgument(
        'auto_enable', default_value='false',
        description='Auto-enable drives on startup (UNSAFE — keep false for first test)')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock')

    declare_use_fmr_gate = DeclareLaunchArgument(
        'use_fmr_gate', default_value='true',
        description='Enable deterministic FMR clearance / E-Stop safety gate before TongYi motor driver')

    declare_config_file = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('polebot_bringup'),
            'config',
            'tongyi_canopen_params.yaml',
        ]),
        description='Path to tongyi_canopen_driver YAML config')

    # =================== CAN Interface Setup ===================
    # Check if CAN interface is already UP (e.g. configured on Fedora host / udev);
    # only attempt sudo ip link setup if it is currently DOWN.
    setup_can = ExecuteProcess(
        cmd=[
            'bash', '-c',
            [
                'IFACE="', can_interface, '"; ',
                'if ip link show "$IFACE" 2>/dev/null | grep -q "state UP"; then ',
                '  echo "[polebot_motor] CAN interface $IFACE is already UP — ready."; ',
                'else ',
                '  (sudo -n ip link set "$IFACE" down 2>/dev/null || true) && ',
                '  sudo -n ip link set "$IFACE" type can bitrate 500000 && ',
                '  sudo -n ip link set "$IFACE" txqueuelen 1000 && ',
                '  sudo -n ip link set "$IFACE" up && ',
                '  echo "[polebot_motor] CAN interface $IFACE is UP at 500kbps" || ',
                '  echo "[polebot_motor] WARN: $IFACE is DOWN. Run amr-can0-up or amr-hw-setup on Fedora host!"; ',
                'fi',
            ]
        ],
        output='screen',
    )

    # =================== FMR / E-Stop Velocity Safety Gate ===================
    safety_gate_node = Node(
        package='polebot_bringup',
        executable='cmd_vel_safety_gate.py',
        name='cmd_vel_safety_gate',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'nav_topic': '/cmd_vel',
            'fmr_hold_topic': '/cmd_vel_fmr_hold',
            'estop_topic': '/cmd_vel_estop',
            'out_topic': '/polebot/cmd_vel_gated',
            'status_topic': '/polebot/cmd_vel_gate_status',
            'fmr_hold_timeout_s': 0.30,
        }],
        condition=IfCondition(use_fmr_gate),
    )

    # =================== TongYi CANopen Node ===================
    tongyi_gated_node = Node(
        package='tongyi_canopen_driver',
        executable='tongyi_canopen_node',
        name='tongyi_canopen_node',
        namespace='polebot',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'can_interface': can_interface,
                'auto_enable': auto_enable,
            },
        ],
        remappings=[
            # Subscribes to safety-gated velocity (FMR hold prio 100 > /cmd_vel prio 10)
            ('/polebot/cmd_vel', '/polebot/cmd_vel_gated'),
            ('/polebot/odom',    '/odom'),
        ],
        condition=IfCondition(use_fmr_gate),
    )

    from launch.conditions import UnlessCondition
    tongyi_direct_node = Node(
        package='tongyi_canopen_driver',
        executable='tongyi_canopen_node',
        name='tongyi_canopen_node',
        namespace='polebot',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': use_sim_time,
                'can_interface': can_interface,
                'auto_enable': auto_enable,
            },
        ],
        remappings=[
            ('/polebot/cmd_vel', '/cmd_vel'),
            ('/polebot/odom',    '/odom'),
        ],
        condition=UnlessCondition(use_fmr_gate),
    )

    # =================== Launch Description ===================
    return LaunchDescription([
        declare_can_interface,
        declare_auto_enable,
        declare_use_sim_time,
        declare_use_fmr_gate,
        declare_config_file,

        # Step 1: bring up CAN interface + safety gate
        setup_can,
        safety_gate_node,

        # Step 2: launch driver node (1 second after CAN is up)
        TimerAction(period=1.0, actions=[tongyi_gated_node, tongyi_direct_node]),
    ])
