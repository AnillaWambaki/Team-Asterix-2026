import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    bringup_pkg = get_package_share_directory("navigation")
    nav2_bringup_pkg = get_package_share_directory("nav2_bringup")

    nav2_params_file = os.path.join(bringup_pkg, "config", "nav2_params.yaml")
    twist_mux_params_file = os.path.join(bringup_pkg, "config", "twist_mux.yaml")
    bt_xml = os.path.join(bringup_pkg, "behavior_trees", "navigate_to_pose_gate_aware.xml")

    map_yaml_file = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    localization_enabled = LaunchConfiguration("localization")

    declare_args = [
        DeclareLaunchArgument(
            "map",
            default_value=os.path.join(bringup_pkg, "maps", "gamefield.yaml"),
            description="Map yaml (saved by mapping_run.py, gate erased)",
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="true when running against Gazebo"),
        DeclareLaunchArgument(
            "localization", default_value="true",
            description="Start map_server + AMCL here. Set false when "
                        "launch_sim.launch.py localization:=true already runs them."),
        # The gate-aware tree deliberately never replans while a path looks
        # blocked (it backs up and waits for the gate). In an ordinary room the
        # costmap shifts a cell or two all the time, so that means backing up
        # on every goal; Nav2's own tree (1 Hz replanning) suits a room:
        #   bt_xml:=/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml
        DeclareLaunchArgument(
            "bt_xml", default_value=bt_xml,
            description="NavigateToPose behavior tree (absolute path)"),
        DeclareLaunchArgument(
            "scan_filter", default_value="false",
            description="Start scan_level_filter here. Needed with localization:=false "
                        "on the real robot (slam_toolbox map); the sim's own "
                        "localization already runs it."),
    ]

    # The tree needs an absolute path, so inject it into the params rather
    # than hard-coding one in nav2_params.yaml.
    nav2_params = RewrittenYaml(
        source_file=nav2_params_file,
        param_rewrites={"default_nav_to_pose_bt_xml": LaunchConfiguration("bt_xml")},
        convert_types=True,
    )

    # -----------------------------
    # Localization: map_server + AMCL + scan_level_filter (amcl.launch.py)
    # -----------------------------
    # NOTE: Nav2's navigation_launch.py does NOT push a namespace onto its
    # nodes, so they run in the GLOBAL namespace; nav2_params.yaml uses
    # explicit /asterixbot/... topics to reach the robot's topics.
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, "launch", "amcl.launch.py")),
        launch_arguments={"map": map_yaml_file, "use_sim_time": use_sim_time}.items(),
        condition=IfCondition(localization_enabled),
    )

    # -----------------------------
    # Navigation (planner, controller, behaviors, bt_navigator, ...)
    # -----------------------------
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_pkg, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "params_file": nav2_params,
            "use_sim_time": use_sim_time,
            "autostart": "true",
        }.items(),
    )

    # -----------------------------
    # twist_mux
    # -----------------------------
    # Runs globally (no namespace), matching the manual command this
    # replaces. Subscribes to "cmd_vel" (global) per twist_mux.yaml,
    # which matches collision_monitor's cmd_vel_out_topic ("cmd_vel",
    # also global per nav2_params.yaml) - that link was already correct.
    # Publishes plain (unstamped) Twist to cmd_vel_unstamped - twist_mux
    # does not reliably support TwistStamped output on Jazzy, so a
    # separate twist_stamper node (below) does that conversion instead
    # of relying on twist_mux's finicky 'use_stamped' parameter.
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[twist_mux_params_file, {"use_sim_time": use_sim_time}],
        remappings=[
            ("cmd_vel_out", "cmd_vel_unstamped"),
        ],
    )

    # -----------------------------
    # twist_stamper: bridges twist_mux's unstamped output to the
    # TwistStamped + namespaced topic diff_cont actually expects
    # (Jazzy's diff_drive_controller requires TwistStamped - see
    # launch_robot.launch.py's cmd_vel remap to /asterixbot/cmd_vel).
    # -----------------------------
    twist_stamper = Node(
        package="twist_stamper",
        executable="twist_stamper",
        name="twist_stamper",
        output="screen",
        # stamps with this node's clock - must be sim time in Gazebo or
        # diff_cont drops every command as stale
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("cmd_vel_in", "cmd_vel_unstamped"),
            ("cmd_vel_out", "/asterixbot/cmd_vel"),
        ],
    )

    # -----------------------------
    # scan_level_filter on its own: the costmaps and collision_monitor read
    # /asterixbot/scan_level, which amcl.launch.py normally starts. Without
    # AMCL (e.g. driving on slam_toolbox's live map) nothing publishes it and
    # collision_monitor blocks every command ("invalid source").
    # -----------------------------
    scan_filter = Node(
        package="navigation",
        executable="scan_level_filter.py",
        name="scan_level_filter",
        namespace="asterixbot",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("scan_filter")),
    )

    return LaunchDescription(
        [
            *declare_args,
            localization,
            scan_filter,
            navigation,
            twist_mux,
            twist_stamper,
        ]
    )

    # -------LAUNCH COMMAND--------
    # First, in another terminal, bring up the robot itself:
    #   ros2 launch bringup asterix_bringup.launch.py
    # Then, once that's stable, bring up localization/navigation/twist_mux:
    #   ros2 launch navigation nav2_bringup.launch.py
    # Simulation (launch_sim.launch.py ... localization:=true already runs AMCL):
    #   ros2 launch navigation nav2_bringup.launch.py use_sim_time:=true localization:=false
    #
    # If you don't have twist_stamper installed yet:
    #   sudo apt install ros-jazzy-twist-stamper
    #   ros2 lifecycle get /map_server
    #   ros2 lifecycle get /amcl
    #   ros2 topic hz /cmd_vel               collision_monitor's output
    #   ros2 topic hz /cmd_vel_unstamped     twist_mux's output
    #   ros2 topic hz /asterixbot/cmd_vel       twist_stamper's final output -> what diff_cont actually receives
    #   ros2 topic pub /asterixbot/cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.3}}}" -r 10
    #   ros2 topic echo /asterixbot/odom --once