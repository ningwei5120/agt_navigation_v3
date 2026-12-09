import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_layout = os.path.join(
        get_package_share_directory('agt_chassis_adapters'),
        'config', 'layouts', 'bunker_mid360.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'layout_file', default_value=default_layout,
            description='Chassis layout YAML: base_link and sensor mount transforms.'),
        Node(
            package='agt_chassis_adapters',
            executable='chassis_tf_publisher',
            name='agt_chassis_tf_publisher',
            output='screen',
            parameters=[{'layout_file': LaunchConfiguration('layout_file')}],
        ),
    ])
