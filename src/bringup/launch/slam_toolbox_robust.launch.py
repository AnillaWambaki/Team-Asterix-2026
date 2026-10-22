"""slam_toolbox (mapping) for the real robot, started so it cannot miss its CONFIGURE.

Replaces slam_toolbox's online_async_launch.py, which emits CONFIGURE immediately after
the process starts and fails on a slow Raspberry Pi. Here the node is started as a
lifecycle node and `lifecycle_starter.py` waits for it, configures and activates it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('navigation'), 'config', 'slam_toolbox.yaml')
    params = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', namespace='', output='screen',
        parameters=[params, {'use_sim_time': use_sim_time, 'use_lifecycle_manager': False}],
    )
    starter = Node(
        package='bringup', executable='lifecycle_starter.py', name='slam_lifecycle_starter',
        output='screen',
        parameters=[{'target': '/slam_toolbox', 'timeout': 180.0, 'use_sim_time': False}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('slam_params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        slam,
        starter,
    ])
