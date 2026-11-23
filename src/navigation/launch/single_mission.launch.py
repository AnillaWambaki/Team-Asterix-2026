import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('navigation'), 'config', 'stations.yaml')
    waste_type = LaunchConfiguration('waste_type')
    use_offloader = LaunchConfiguration('use_offloader')

    return LaunchDescription([
        DeclareLaunchArgument('waste_type', default_value='metal',
                              description='metal | organic | plastic'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_offloader', default_value='true',
                              description='Start the hopper door node.'),
        DeclareLaunchArgument('arm_port', default_value='/dev/ttyACM0',
                              description='ESP32 port NOT used by ros2_control.'),
        DeclareLaunchArgument('open_deg', default_value='90'),
        DeclareLaunchArgument('closed_deg', default_value='0'),
        DeclareLaunchArgument('dwell_s', default_value='3.0'),
        DeclareLaunchArgument('visit_gate', default_value='false'),
        DeclareLaunchArgument('visit_obstacle', default_value='false'),

        Node(package='navigation', executable='offloader.py', name='offloader',
             condition=IfCondition(use_offloader),
             parameters=[{'port': LaunchConfiguration('arm_port'),
                          'open_deg': LaunchConfiguration('open_deg'),
                          'closed_deg': LaunchConfiguration('closed_deg'),
                          'dwell_s': LaunchConfiguration('dwell_s'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),

        Node(package='navigation', executable='mission_run.py', name='mission_run',
             parameters=[cfg, {'waste_type': waste_type,
                               'visit_gate': LaunchConfiguration('visit_gate'),
                               'visit_obstacle': LaunchConfiguration('visit_obstacle'),
                               'require_offloader': use_offloader,
                               'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
    ])
