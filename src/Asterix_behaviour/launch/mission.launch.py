import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('asterix_behaviour'),
        'config',
        'bins.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'allow_uncalibrated',
            default_value='false',
            description='Drive to the placeholder bin coordinates (simulation only).',
        ),
        Node(
            package='navigation',
            executable='mission_manager.py',
            name='mission_manager',
            parameters=[
                config,
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'allow_uncalibrated': LaunchConfiguration('allow_uncalibrated'),
                },
            ],
            output='screen',
        ),
    ])
