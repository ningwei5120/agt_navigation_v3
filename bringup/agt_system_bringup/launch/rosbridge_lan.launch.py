"""Expose rosbridge_server on the farm LAN for the fleet platform / Qt HMI.

SECURITY: rosbridge has no authentication by default. Bind it only on the
trusted farm LAN and never port-forward it to the public internet. If an
extra guard is required, configure rosbridge's password file externally.

Usage:
  ros2 launch agt_system_bringup rosbridge_lan.launch.py port:=9090
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    port = LaunchConfiguration('port')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9090',
                              description='rosbridge websocket port (LAN only)'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                FindPackageShare('rosbridge_server'), '/launch/rosbridge_websocket_launch.xml'
            ]),
            launch_arguments={'port': port}.items(),
        ),
    ])
