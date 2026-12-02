import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    launch_battery = LaunchConfiguration('launch_battery', default='false')

    # Path to the www directory inside the package's share folder
    www_dir = os.path.join(
        get_package_share_directory('polebot_web_interface'),
        'www'
    )

    # 1. Start the Python HTTP Server on port 8000
    http_server = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', '8000', '-d', www_dir],
        output='screen'
    )

    # 2. Start rosbridge_websocket on port 9090
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        parameters=[{
            'port': 9090,
        }]
    )

    # 3. Start the Web Backend on port 5050 (API & Dashboard)
    web_backend_node = Node(
        package='polebot_web_interface',
        executable='web_backend',
        name='web_backend',
        output='screen'
    )

    # 4. Start rosapi (required for SLAM status check)
    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        output='screen'
    )

    # 5. Optional PZEM-017 Battery Monitor (enable on physical hardware with launch_battery:=true)
    battery_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_sensors'),
                'launch',
                'battery.launch.py',
            ])
        ]),
        condition=IfCondition(launch_battery),
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_battery', default_value='false',
                              description='Launch PZEM-017 RS485 battery monitor node'),
        http_server,
        rosbridge_node,
        web_backend_node,
        rosapi_node,
        battery_launch,
    ])
