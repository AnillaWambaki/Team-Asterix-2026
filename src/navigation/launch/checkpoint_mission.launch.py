import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory('navigation'), 'config', 'checkpoints.yaml')
    return LaunchDescription([
        Node(
            package='navigation',
            executable='checkpoint_mission.py',
            name='checkpoint_mission',
            parameters=[cfg],
            output='screen',
        ),
    ])
