import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    slam_params = os.path.join(
        get_package_share_directory("navigation"),
        "config",
        "slam_toolbox.yaml",
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("slam_toolbox"),
                "launch",
                "online_async_launch.py",
            )
        ),
        launch_arguments={
            # FIXED: was "true". There's no /clock publisher on real
            # hardware, so slam_toolbox's node clock never advances
            # against real sensor timestamps with sim time on - this
            # can stall TF lookups and scan buffering, degrading or
            # corrupting the resulting map. slam_toolbox.yaml itself
            # already declares use_sim_time: false, and
            # asterixbot_bringup.launch.py's inline slam_toolbox include
            # already does this correctly - this file was the
            # inconsistent one.
            # launch_sim.launch.py passes use_sim_time:=true; real robot
            # keeps the default false.
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            # NOTE: online_async_launch.py declares this argument as
            # "slam_params_file", not "params_file". A key that doesn't
            # match is silently dropped by launch (no error), and
            # slam_toolbox falls back to its own bundled default params
            # (including scan_topic: /scan) instead of this file.
            "slam_params_file": slam_params,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="true in Gazebo (/clock), false on the real robot",
        ),
        slam_launch
    ])