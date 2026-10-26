"""Whole robot in one launch - what the asterix-robot boot service runs.

  1. bringup asterix_bringup   ESP32 base (motors, encoders, IMU, servos,
                               ultrasonic), lidar, EKF (+ slam_toolbox, slam:=true)
  2. navigation nav2_bringup   Nav2                        (after nav_delay s)
       saved map (default):    map_server + AMCL + scan filter, gate-aware tree
       slam:=true:             slam_toolbox's live map, scan filter on its own,
                               Nav2's standard replanning tree (suits a room)
  3. vision                    camera classifier           (use_vision:=true)
  4. mission_tree              the run                     (after mission_delay s)

wait_for_start:=true (default): the robot holds still until
  ros2 topic pub --once -w 1 /mission/start std_msgs/msg/Empty
and after each run the tree restarts and waits again.
wait_for_start:=false: the run starts by itself once Nav2 is up, once.

  ros2 launch mission robot.launch.py [map:=...] [params:=...] [use_vision:=false] [nav_bt:=fast]
  ros2 launch mission robot.launch.py slam:=true params:=<test yaml> wait_for_start:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

STANDARD_BT = '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/' \
              'navigate_to_pose_w_replanning_and_recovery.xml'


def include(pkg, name, args=None, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), 'launch', name)),
        launch_arguments=(args or {}).items(), condition=condition)


def robot(context):
    slam = LaunchConfiguration('slam').perform(context).lower() == 'true'
    wait = LaunchConfiguration('wait_for_start').perform(context).lower() == 'true'

    nav_args = {'map': LaunchConfiguration('map')}
    if slam:
        # asterix_bringup starts scan_level_filter itself with slam:=true (SLAM reads
        # the filtered scan), so Nav2's launch must not start a second one
        nav_args.update({'localization': 'false', 'scan_filter': 'false', 'bt_xml': STANDARD_BT})

    # nav_bt: fast | gate | /full/path.xml  (empty = nav2_bringup's own default)
    nav_bt = LaunchConfiguration('nav_bt').perform(context)
    trees = os.path.join(get_package_share_directory('navigation'), 'behavior_trees')
    nav_bt = {'fast': os.path.join(trees, 'navigate_to_pose_fast.xml'),
              'gate': os.path.join(trees, 'navigate_to_pose_gate_aware.xml')}.get(nav_bt, nav_bt)
    if nav_bt:
        nav_args['bt_xml'] = nav_bt

    return [
        include('bringup', 'asterix_bringup.launch.py', {'slam': 'true' if slam else 'false'}),
        include('vision', 'vision.launch.py', condition=IfCondition(LaunchConfiguration('use_vision'))),
        TimerAction(period=LaunchConfiguration('nav_delay'), actions=[
            include('navigation', 'nav2_bringup.launch.py', nav_args),
        ]),
        TimerAction(period=LaunchConfiguration('mission_delay'), actions=[
            # respawn only when it waits for a start - otherwise it would run again
            Node(package='mission', executable='mission_tree.py', name='mission_tree',
                 parameters=[LaunchConfiguration('params'), {'wait_for_start': wait}],
                 respawn=wait, respawn_delay=2.0, output='screen'),
        ]),
    ]


def generate_launch_description():
    navigation = get_package_share_directory('navigation')
    mission = get_package_share_directory('mission')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(navigation, 'maps', 'gamefield.yaml'),
                              description='Saved map for AMCL/Nav2 (gate erased); unused with slam:=true'),
        DeclareLaunchArgument('slam', default_value='false',
                              description='Drive on slam_toolbox\'s live map instead of a saved one'),
        DeclareLaunchArgument('params', default_value=os.path.join(mission, 'config', 'mission.yaml'),
                              description='Mission parameters (poses, timings)'),
        DeclareLaunchArgument('nav_bt', default_value='',
                              description="Nav2 NavigateToPose tree: 'fast' (replans every 1 s, short "
                                          "recoveries - rooms and corridors), 'gate' (competition gate-aware "
                                          "tree) or a full path. Empty = nav2_bringup's default"),
        DeclareLaunchArgument('wait_for_start', default_value='true'),
        DeclareLaunchArgument('use_vision', default_value='true'),
        # Nav2 needs the base's TF and odometry; the mission needs Nav2 active.
        DeclareLaunchArgument('nav_delay', default_value='5.0'),
        DeclareLaunchArgument('mission_delay', default_value='20.0'),
        OpaqueFunction(function=robot),
    ])
