import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('mission'), 'config', 'mission.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=cfg,
                              description='Mission parameters (poses, timings)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='mission', executable='mission_tree.py', name='mission_tree',
             parameters=[LaunchConfiguration('params'),
                         {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
    ])
