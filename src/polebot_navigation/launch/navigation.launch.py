import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def _resolve_maps_dir(polebot_nav_dir):
    if os.environ.get('POLEBOT_MAPS_DIR'):
        return os.environ['POLEBOT_MAPS_DIR']
    if os.environ.get('POLEBOT_WS_DIR'):
        return os.path.join(os.environ['POLEBOT_WS_DIR'], 'maps')
    for start in (os.path.realpath(__file__), polebot_nav_dir):
        d = os.path.dirname(start)
        for _ in range(10):
            if os.path.isdir(os.path.join(d, 'maps')) and os.path.isdir(os.path.join(d, 'src')):
                return os.path.join(d, 'maps')
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    return os.path.join(os.path.expanduser('~'), 'Desktop', 'AMR-POLEBOT-WS', 'maps')


def generate_launch_description():
    polebot_nav_dir = get_package_share_directory('polebot_navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file', default=os.path.join(polebot_nav_dir, 'config', 'nav2_params.yaml'))
    lidar_ip = LaunchConfiguration('lidar_ip', default='192.168.0.1')
    launch_lidar = LaunchConfiguration('launch_lidar', default='true')
    launch_description = LaunchConfiguration('launch_description', default='true')
    default_hil = 'true' if os.environ.get('POLEBOT_HIL_MODE', '0').lower() in ('1', 'true', 'yes') else 'false'
    hil_mode = LaunchConfiguration('hil_mode', default=default_hil)
    movement_allowance = LaunchConfiguration('movement_time_allowance', default='180.0' if default_hil == 'true' else '20.0')

    bt_xml_path = os.path.join(
        polebot_nav_dir, 'behavior_trees', 'polebot_obstacle_stop_and_backup.xml'
    )
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'default_nav_to_pose_bt_xml': bt_xml_path,
            'movement_time_allowance': movement_allowance,
        },
        convert_types=True,
    )
    
    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        description='Full path to map yaml file to load')
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')
    declare_launch_lidar_cmd = DeclareLaunchArgument(
        'launch_lidar',
        default_value='true',
        description='Launch physical Autonics LSC LiDAR driver (set false in Gazebo simulation)')
    declare_launch_description_cmd = DeclareLaunchArgument(
        'launch_description',
        default_value='true',
        description='Launch robot_state_publisher (set false if already running in simulation)')
    declare_hil_mode_cmd = DeclareLaunchArgument(
        'hil_mode',
        default_value=default_hil,
        description='Hybrid FMR HIL mode (extends progress_checker allowance for FMR waiting)')
    declare_movement_allowance_cmd = DeclareLaunchArgument(
        'movement_time_allowance',
        default_value='180.0' if default_hil == 'true' else '20.0',
        description='Seconds allowed stationary before FollowPath progress failure (180s in FMR HIL)')

    # 1. Robot Description (URDF & TF Tree)
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_description'),
                'launch',
                'display.launch.py',
            ])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_gui': 'false', # Disable joint state publisher GUI
        }.items(),
        condition=IfCondition(launch_description),
    )

    # 2. LiDAR (Autonics LSC)
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('polebot_sensors'),
                'launch',
                'lidar.launch.py',
            ])
        ]),
        launch_arguments={
            'lidar_ip': lidar_ip,
            'frame_id': 'laser',
        }.items(),
        condition=IfCondition(launch_lidar),
    )

    # 3. Nav2 Bringup
    # NOTE: Nav2 Jazzy bringup_launch.py uses PythonExpression() to evaluate
    # conditions such as `slam and use_localization`. These are evaluated as
    # raw Python expressions, so booleans MUST use Python-style capitalized
    # True/False (not 'true'/'false' which would cause NameError).
    nav2_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'autostart': 'True',          # Must be capital — evaluated as Python
            'slam': 'False',              # Must be capital — evaluated as Python
            'use_localization': 'True',   # Must be capital — evaluated as Python
            'use_composition': 'False',   # Must be capital — evaluated as Python
            'params_file': configured_params
        }.items()
    )
    # 4. Costmap Filters
    # Dynamically resolve workspace maps directory for masks
    default_maps_dir = _resolve_maps_dir(polebot_nav_dir)
    costmap_filters_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(polebot_nav_dir, 'launch', 'costmap_filters.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': configured_params,
            'keepout_mask': os.path.join(default_maps_dir, 'keepout_mask.yaml'),
            'speed_mask': os.path.join(default_maps_dir, 'speed_mask.yaml')
        }.items()
    )

    ld = LaunchDescription()
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_launch_lidar_cmd)
    ld.add_action(declare_launch_description_cmd)
    ld.add_action(declare_hil_mode_cmd)
    ld.add_action(declare_movement_allowance_cmd)
    
    # Add all essential components
    ld.add_action(robot_description_launch)
    ld.add_action(lidar_launch)
    
    # Start Nav2 after a short delay to ensure TF and Sensors are up
    ld.add_action(TimerAction(period=2.0, actions=[nav2_bringup_cmd]))
    ld.add_action(TimerAction(period=2.5, actions=[costmap_filters_cmd]))

    return ld
