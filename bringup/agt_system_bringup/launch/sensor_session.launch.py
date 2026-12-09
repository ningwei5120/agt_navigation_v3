"""Start field sensor drivers once for both mapping and navigation modes."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def _include(
    package: str,
    launch_file: str,
    condition,
    arguments=None,
    launch_directory: str = 'launch',
):
    share = Path(get_package_share_directory(package))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / launch_directory / launch_file)),
        condition=condition,
        launch_arguments=(arguments or {}).items(),
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    try:
        description_share = Path(get_package_share_directory('tracked_chassis_description'))
        default_calibration = str(description_share / 'config' / 'field_acceptance.yaml')
    except Exception:  # noqa: BLE001 - externalized layout TF is the default path
        # The URDF chain is optional on this branch: new chassis layouts are
        # described by chassis_layout_file. Only fail if the URDF path is
        # explicitly enabled without the package installed.
        default_calibration = ''
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'use_layout_tf',
            default_value='true',
            description=(
                'Publish sensor/base static TF from chassis_layout_file '
                '(externalized chassis layout) instead of the URDF chain.'),
        ),
        DeclareLaunchArgument(
            'chassis_layout_file',
            default_value=str(
                Path(get_package_share_directory('agt_chassis_adapters'))
                / 'config' / 'layouts' / 'bunker_mid360.yaml'),
            description='Chassis layout YAML consumed by chassis_tf_publisher.',
        ),
        DeclareLaunchArgument(
            'enable_robot_description',
            default_value='false',
            description=(
                'Publish the legacy tracked_chassis_description URDF chain. '
                'Do not combine with use_layout_tf:true; duplicate parent frames '
                'break TF.'),
        ),
        DeclareLaunchArgument(
            'robot_description_calibration_file',
            default_value=default_calibration,
            description='Calibration YAML passed to tracked_chassis_description Xacro.',
        ),
        DeclareLaunchArgument('enable_mid360', default_value='true'),
        DeclareLaunchArgument('enable_bunker_can', default_value='true'),
        DeclareLaunchArgument('enable_rtk', default_value='true'),
        DeclareLaunchArgument(
            'enable_rtk_manager', default_value='true',
            description='Start the RTK diagnostic manager alongside the RTK data driver.',
        ),
        DeclareLaunchArgument('enable_camera_gimbal', default_value='true'),
        DeclareLaunchArgument('bunker_can_port', default_value='can0'),
        DeclareLaunchArgument('camera_device_path', default_value='/dev/video0'),
        DeclareLaunchArgument(
            'gimbal_port_name',
            default_value='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
        ),

        # Sensor frames must outlive mapping and navigation mode processes.
        # Externalized chassis layout: this single YAML is the only source of
        # sensor/base placement for the stack. New chassis = new layout file.
        _include(
            'agt_chassis_adapters', 'chassis_tf.launch.py',
            IfCondition(LaunchConfiguration('use_layout_tf')),
            {'layout_file': LaunchConfiguration('chassis_layout_file')},
        ),
        # Legacy URDF chain stays optional and is resolved lazily so parsing
        # this launch never requires tracked_chassis_description to exist.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                FindPackageShare('tracked_chassis_description'),
                '/launch/display.launch.py',
            ]),
            condition=IfCondition(LaunchConfiguration('enable_robot_description')),
            launch_arguments={
                'calibration_file': LaunchConfiguration(
                    'robot_description_calibration_file'),
                'start_rviz': 'false',
            }.items(),
        ),
        _include(
            'livox_ros_driver2', 'msg_MID360_launch.py',
            IfCondition(LaunchConfiguration('enable_mid360')),
            launch_directory='launch_ROS2',
        ),
        # Bunker CAN driver is resolved lazily: the vendor package lives outside
        # this stack and is only required when the Bunker base is actually used.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                FindPackageShare('bunker_base'),
                '/launch/bunker_base.launch.py',
            ]),
            condition=IfCondition(LaunchConfiguration('enable_bunker_can')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'port_name': LaunchConfiguration('bunker_can_port'),
                'odom_topic_name': '/wheel/odom',
            }.items(),
        ),
        _include(
            'agt_asensing_driver', 'asensing.launch.py',
            IfCondition(LaunchConfiguration('enable_rtk')),
        ),
        _include(
            'agt_rtk_manager', 'rtk_manager.launch.py',
            IfCondition(LaunchConfiguration('enable_rtk_manager')),
        ),
        _include(
            'autolabor_c1_bringup', 'autolabor_c1.launch.py',
            IfCondition(LaunchConfiguration('enable_camera_gimbal')),
            {
                'device_path': LaunchConfiguration('camera_device_path'),
                'port_name': LaunchConfiguration('gimbal_port_name'),
                'gui': 'false',
            },
        ),
    ])
