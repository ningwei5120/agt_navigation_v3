import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('agt_chassis_adapters'),
        'config', 'bunker_chassis_adapter.yaml')
    return LaunchDescription([
        Node(
            package='agt_chassis_adapters',
            executable='bunker_chassis_adapter',
            name='agt_bunker_chassis_adapter',
            output='screen',
            parameters=[config],
        ),
    ])
