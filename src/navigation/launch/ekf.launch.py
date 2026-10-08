import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # -----------------------------
    # EKF (robot_localization)
    # -----------------------------
    # Fuses /asterixbot/wheel_odom (diff_cont) with /asterixbot/imu and
    # publishes odom -> base_footprint plus the fused /asterixbot/odom that
    # Nav2, slam_toolbox, AMCL and RViz all use. See config/ekf.yaml.
    use_sim_time = LaunchConfiguration("use_sim_time")

    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        namespace="asterixbot",
        output="screen",
        parameters=[
            os.path.join(
                get_package_share_directory("navigation"),
                "config",
                "ekf.yaml",
            ),
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            ("odometry/filtered", "/asterixbot/odom"),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="true in Gazebo (/clock), false on the real robot",
            ),
            ekf,
        ]
    )
