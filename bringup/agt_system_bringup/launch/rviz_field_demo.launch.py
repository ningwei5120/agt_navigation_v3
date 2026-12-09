import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, condition=None, arguments=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def _find_package_metadata(map_path: Path):
    for directory in (map_path.parent, *map_path.parents):
        candidate = directory / 'metadata.yaml'
        if candidate.is_file():
            return candidate
    return None


def _validate_same_map_package(context):
    """Prove the three asset paths come from one validated Map Package.

    metadata.yaml is the only authority for cross-asset consistency. When it is
    present above the navigation map, its SHA-256 table is enforced here: this
    catches the documented failure mode of mixing a bag, PCD and PGM from
    different mapping runs. Loose assets without a package remain usable only
    with require_map_package_metadata:=false.
    """
    map_path = Path(os.path.expanduser(
        LaunchConfiguration('map').perform(context))).resolve()
    global_map = Path(os.path.expanduser(
        LaunchConfiguration('global_map').perform(context))).resolve()
    assets_value = LaunchConfiguration('relocalization_assets').perform(context).strip()
    assets_dir = Path(os.path.expanduser(assets_value)).resolve() if assets_value else None
    require_metadata = str(LaunchConfiguration(
        'require_map_package_metadata').perform(context)).strip().lower() not in (
            'false', '0', 'no')

    metadata = _find_package_metadata(map_path)
    if metadata is None:
        message = (
            f'no Map Package metadata.yaml found above {map_path}; the three asset '
            'paths cannot be proven to come from the same package')
        if require_metadata:
            raise RuntimeError(
                f'agt rviz field demo: {message}. Create a validated Map Package with '
                'agt_map_manager create_map_package, or set '
                'require_map_package_metadata:=false for a deliberate loose-asset run.')
        print(f'[agt rviz field demo] WARNING: {message}')
        return

    try:
        from agt_map_manager.map_package import validate_package
    except ImportError as exc:
        message = f'cannot import agt_map_manager for Map Package validation: {exc}'
        if require_metadata:
            raise RuntimeError(
                f'agt rviz field demo: {message}. Install agt_map_manager or set '
                'require_map_package_metadata:=false.')
        print(f'[agt rviz field demo] WARNING: {message}')
        return

    package = validate_package(metadata, verify_hashes=True)
    if not package.valid:
        raise RuntimeError(
            'agt rviz field demo: Map Package validation failed: '
            f'{package.reason} ({metadata})')

    mismatches = []
    expected_nav = package.assets['navigation_map'].path.resolve()
    expected_loc = package.assets['localization_map'].path.resolve()
    if expected_nav != map_path:
        mismatches.append(f'map={map_path} != package navigation_map={expected_nav}')
    if expected_loc != global_map:
        mismatches.append(f'global_map={global_map} != package localization_map={expected_loc}')
    if assets_dir is not None:
        reloc = package.assets.get('relocalization_assets')
        if reloc is None:
            mismatches.append('package metadata does not declare relocalization_assets')
        elif reloc.path.resolve() != assets_dir:
            mismatches.append(
                f'relocalization_assets={assets_dir} != package asset={reloc.path.resolve()}')
    if mismatches:
        raise RuntimeError(
            'agt rviz field demo: asset paths do not belong to the same Map Package: '
            + '; '.join(mismatches))
    print(
        f'[agt rviz field demo] Map Package OK: {package.map_id}/{package.map_version} '
        f'({package.package_path}, sha256 verified)')


def _validate_required_files(context):
    required = {
        'map': LaunchConfiguration('map').perform(context),
        'global_map': LaunchConfiguration('global_map').perform(context),
    }
    optional_assets = LaunchConfiguration('relocalization_assets').perform(context)
    for label, value in required.items():
        path = os.path.expanduser(value)
        if not value or not os.path.isfile(path):
            raise RuntimeError(f'agt rviz field demo: {label} file does not exist: {value!r}')
    if optional_assets:
        path = os.path.expanduser(optional_assets)
        if not os.path.isdir(path):
            raise RuntimeError(
                f'agt rviz field demo: relocalization_assets directory does not exist: {optional_assets!r}')
    _validate_same_map_package(context)
    return []


def generate_launch_description():
    map_file = LaunchConfiguration('map')
    global_map = LaunchConfiguration('global_map')
    relocalization_assets = LaunchConfiguration('relocalization_assets')
    map_id = LaunchConfiguration('map_id')
    mission_dir = LaunchConfiguration('mission_dir')
    use_sim_time = LaunchConfiguration('use_sim_time')
    auto_relocalize = LaunchConfiguration('auto_relocalize')
    relocalization_executable = LaunchConfiguration('relocalization_executable')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    batch_config = LaunchConfiguration('batch_config')
    livox_bridge_params_file = LaunchConfiguration('livox_bridge_params_file')
    enable_rtk = LaunchConfiguration('enable_rtk')
    enable_map_tracking = LaunchConfiguration('enable_map_tracking')
    launch_rviz = LaunchConfiguration('launch_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    lidar_topic = LaunchConfiguration('lidar_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    obstacle_rear_sector_enabled = LaunchConfiguration('obstacle_rear_sector_enabled')
    obstacle_statistics_output = LaunchConfiguration('obstacle_statistics_output')
    obstacle_debug_log_interval_sec = LaunchConfiguration('obstacle_debug_log_interval_sec')
    enable_chassis_adapter = LaunchConfiguration('enable_chassis_adapter')
    robot_id = LaunchConfiguration('robot_id')
    robot_name = LaunchConfiguration('robot_name')

    default_rviz = os.path.join(
        get_package_share_directory('agt_rviz_patrol'), 'config', 'agt_rviz_demo.rviz')
    default_nav2_params = os.path.join(
        get_package_share_directory('agt_nav2_bringup'), 'config', 'nav2_params.yaml')
    default_batch_config = os.path.join(
        get_package_share_directory('agt_navigation_runtime'), 'config', 'batch_lio_mid360.yaml')
    default_livox_bridge_params = os.path.join(
        get_package_share_directory('agt_livox_tools'), 'config', 'custom_to_pointcloud2.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to converted Nav2 map.yaml'),
        DeclareLaunchArgument('global_map', description='Absolute path to the matching final global_map.pcd'),
        DeclareLaunchArgument(
            'require_map_package_metadata', default_value='true',
            description=(
                'Fail fast unless the three asset paths match one validated Map Package '
                '(metadata.yaml + SHA-256). Set false only for a deliberate loose-asset run.')),
        DeclareLaunchArgument(
            'relocalization_assets', default_value='',
            description='Optional output directory from build_relocalization_assets.'),
        DeclareLaunchArgument('map_id', default_value='rviz_field_demo'),
        DeclareLaunchArgument(
            'mission_dir', default_value='~/.ros/agt_rviz_patrol',
            description='Directory where operator-approved inspection mission YAML files are stored.'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'nav2_params_file', default_value=default_nav2_params,
            description='Nav2 parameter file; kept unique to avoid params_file collisions.'),
        DeclareLaunchArgument(
            'batch_config', default_value=default_batch_config,
            description='Canonical Batch-LIO runtime config shared with odometry and relocalization.'),
        DeclareLaunchArgument(
            'livox_bridge_params_file', default_value=default_livox_bridge_params,
            description='Livox bridge parameter file; kept unique to avoid params_file collisions.'),
        DeclareLaunchArgument(
            'auto_relocalize', default_value='true',
            description='Automatically request stationary global relocalization after startup.'),
        DeclareLaunchArgument(
            'relocalization_executable', default_value='global_relocalization',
            description='Select global BBS+GICP or manual-seed GICP relocalization executable.'),
        DeclareLaunchArgument('enable_rtk', default_value='true'),
        DeclareLaunchArgument(
            'enable_map_tracking', default_value='false',
            description='Enable low-rate local-map GICP correction after global localization.'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument(
            'enable_chassis_adapter', default_value='true',
            description='Bridge /agt/chassis/cmd_vel to the Bunker driver (reference adapter).'),
        DeclareLaunchArgument(
            'robot_id', default_value='', description='Fleet telemetry robot id.'),
        DeclareLaunchArgument(
            'robot_name', default_value='', description='Fleet telemetry display name.'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz),
        DeclareLaunchArgument(
            'lidar_topic', default_value='/livox/lidar',
            description='Live timing-preserving Livox CustomMsg input for Batch-LIO.'),
        DeclareLaunchArgument(
            'imu_topic', default_value='/livox/imu',
            description='Live MID360 IMU input for Batch-LIO.'),
        DeclareLaunchArgument(
            'obstacle_rear_sector_enabled', default_value='false',
            description='Experimental obstacle preprocessor rear sector; false preserves the field baseline.'),
        DeclareLaunchArgument(
            'obstacle_statistics_output', default_value='',
            description='Optional final YAML path for obstacle-filter experiment statistics.'),
        DeclareLaunchArgument(
            'obstacle_debug_log_interval_sec', default_value='0.0',
            description='Obstacle-filter cumulative debug log interval; 0 disables it.'),
        OpaqueFunction(function=_validate_required_files),

        # Hardware prerequisites intentionally stay outside this launch:
        #   livox_ros_driver2, Bunker CAN driver, robot_state_publisher/URDF,
        #   and Autolabor-C1 capability. This launch is the AGT software chain.

        # Navigation odometry: Batch-LIO + frame adapter.
        include('agt_navigation_runtime', 'navigation_lio.launch.py', arguments={
            'use_sim_time': use_sim_time,
            'batch_config': batch_config,
            'lidar_topic': lidar_topic,
            'imu_topic': imu_topic,
        }),

        # Secondary PointCloud2 branch for local obstacles and global relocalization.
        # The timing-preserving CustomMsg stays directly connected to Batch-LIO.
        include('agt_livox_tools', 'livox_format_bridge.launch.py', arguments={
            'livox_bridge_params_file': livox_bridge_params_file,
        }),
        include('agt_pointcloud_preprocessor', 'obstacle_cloud.launch.py', arguments={
            'rear_sector_enabled': obstacle_rear_sector_enabled,
            'statistics_output': obstacle_statistics_output,
            'debug_log_interval_sec': obstacle_debug_log_interval_sec,
        }),

        # Startup global localization is automatic by default. The live query
        # uses the secondary PointCloud2 bridge; Batch-LIO keeps the untouched
        # timing-preserving CustomMsg stream. Explicit map paths keep Map Manager
        # hot-switching out of the first vehicle acceptance stage.
        include('agt_global_relocalization', 'global_relocalization.launch.py', arguments={
            'global_map': global_map,
            'relocalization_assets': relocalization_assets,
            'batch_lio_config_file': batch_config,
            'follow_map_manager': 'false',
            'scan_topic': '/agt/livox/points',
            'auto_request': auto_relocalize,
            'relocalization_executable': relocalization_executable,
            'use_sim_time': use_sim_time,
        }),
        include('agt_localization_manager', 'localization_manager.launch.py', arguments={
            'use_sim_time': use_sim_time,
        }),
        include('agt_map_tracker', 'map_tracker.launch.py', condition=IfCondition(enable_map_tracking), arguments={
            'global_map': global_map,
            'scan_topic': '/agt/livox/points',
        }),

        # RTK remains record/diagnostic only and may be disabled without changing localization.
        include('agt_rtk_manager', 'rtk_manager.launch.py', condition=IfCondition(enable_rtk)),

        # Nav2 + 50 Hz base guard + fixed inspection task runtime.
        include('agt_nav2_bringup', 'navigation.launch.py', arguments={
            'map': map_file,
            'use_sim_time': use_sim_time,
            'nav2_params_file': nav2_params_file,
        }),
        include('agt_base_control', 'cmd_vel_guard.launch.py'),
        # Unified chassis contract -> vendor driver (reference Bunker adapter).
        # Replace this include with the adapter of a different chassis; the
        # rest of the stack keeps the same /agt/chassis/cmd_vel contract.
        include('agt_chassis_adapters', 'bunker_chassis_adapter.launch.py',
                condition=IfCondition(enable_chassis_adapter)),
        # One aggregated telemetry stream for the fleet platform (rosbridge).
        Node(package='agt_navigation_runtime', executable='fleet_telemetry',
             name='agt_fleet_telemetry', output='screen',
             parameters=[{'robot_id': robot_id, 'robot_name': robot_name}]),
        include('agt_navigation_runtime', 'runtime.launch.py'),
        include('agt_rviz_patrol', 'rviz_patrol.launch.py', arguments={
            'map_id': map_id,
            'mission_dir': mission_dir,
        }),

        Node(
            package='rviz2',
            executable='rviz2',
            name='agt_field_demo_rviz',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(launch_rviz),
        ),
    ])
