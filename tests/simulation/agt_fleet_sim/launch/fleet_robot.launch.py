"""Launch one simulated AGT robot bundle: sim node + dedicated rosbridge.

Each robot gets its own ROS_DOMAIN_ID and rosbridge websocket port so the
fleet platform connects per-robot exactly like with physical machines:

  ros2 launch agt_fleet_sim fleet_robot.launch.py \
      robot_id:=pick-01 category:=picking domain_id:=41 port:=9091 \
      x:=10.0 y:=10.0

Then add the robot in the platform web UI with:
  URL = ws://<this-machine-ip>:9091
"""
import re

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    robot_id = LaunchConfiguration('robot_id').perform(context)
    params = {
        'robot_id': robot_id,
        'robot_name': LaunchConfiguration('robot_name').perform(context),
        'category': LaunchConfiguration('category').perform(context),
        'spawn_x': float(LaunchConfiguration('x').perform(context)),
        'spawn_y': float(LaunchConfiguration('y').perform(context)),
        'spawn_yaw': float(LaunchConfiguration('yaw').perform(context)),
        'map_id': LaunchConfiguration('map_id').perform(context),
        'map_version': LaunchConfiguration('map_version').perform(context),
    }
    port = LaunchConfiguration('port').perform(context)
    domain = LaunchConfiguration('domain_id').perform(context)

    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        Node(
            package='agt_fleet_sim',
            executable='sim_robot',
            name='agt_fleet_sim_robot_' + re.sub(r'[^A-Za-z0-9_]', '_', robot_id),
            parameters=[params],
            output='screen',
        ),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource([
                FindPackageShare('rosbridge_server'), '/launch/rosbridge_websocket_launch.xml'
            ]),
            launch_arguments={'port': port}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='sim-01'),
        DeclareLaunchArgument('robot_name', default_value=''),
        DeclareLaunchArgument(
            'category', default_value='inspection',
            description='picking | plant_protection | transport | defoliation | inspection'),
        DeclareLaunchArgument('domain_id', default_value='41'),
        DeclareLaunchArgument('port', default_value='9091'),
        DeclareLaunchArgument('x', default_value='10.0'),
        DeclareLaunchArgument('y', default_value='10.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('map_id', default_value='site_a'),
        DeclareLaunchArgument('map_version', default_value='v1'),
        OpaqueFunction(function=launch_setup),
    ])
