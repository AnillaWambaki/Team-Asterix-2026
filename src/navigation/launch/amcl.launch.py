import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # -----------------------------
    # Localization in a saved map: map_server + AMCL
    # -----------------------------
    # AMCL matches the lidar against the static map from the mapping phase
    # and publishes map -> odom, correcting whatever the EKF's odometry gets
    # wrong (e.g. wheels spinning in the sand without the robot moving).
    # Don't run this at the same time as slam_toolbox - both publish
    # map -> odom and /map.
    #
    # The map frame is wherever the robot started the mapping phase, so if
    # it starts from the same spot the default initial pose (0, 0, 0) is
    # right. Otherwise pass x:=/y:=/yaw:=, or use RViz's "2D Pose Estimate".
    #
    #   ros2 launch navigation amcl.launch.py map:=<path>/gamefield.yaml
    bringup_dir = get_package_share_directory("navigation")
    params_file = os.path.join(bringup_dir, "config", "nav2_params.yaml")

    map_yaml = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    x = LaunchConfiguration("x")
    y = LaunchConfiguration("y")
    yaw = LaunchConfiguration("yaw")

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            params_file,
            {"yaml_filename": map_yaml, "use_sim_time": use_sim_time},
        ],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            params_file,
            {
                "use_sim_time": use_sim_time,
                # launch args are strings; AMCL wants doubles
                "initial_pose.x": ParameterValue(x, value_type=float),
                "initial_pose.y": ParameterValue(y, value_type=float),
                "initial_pose.yaw": ParameterValue(yaw, value_type=float),
            },
        ],
    )

    # Blanks the far part of scans while the robot is tilted on a ramp (IMU
    # roll/pitch), so AMCL never sees the tilted scan plane's floor hits.
    scan_level_filter = Node(
        package="navigation",
        executable="scan_level_filter.py",
        name="scan_level_filter",
        namespace="asterixbot",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(bringup_dir, "maps", "gamefield.yaml"),
                description="Map yaml saved by mapping_run.py",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("x", default_value="0.0", description="Initial x in the map frame"),
            DeclareLaunchArgument("y", default_value="0.0", description="Initial y in the map frame"),
            DeclareLaunchArgument("yaw", default_value="0.0", description="Initial yaw in the map frame"),
            scan_level_filter,
            map_server,
            amcl,
            lifecycle_manager,
        ]
    )
