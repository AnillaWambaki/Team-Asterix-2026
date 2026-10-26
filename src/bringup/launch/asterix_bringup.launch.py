import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # -----------------------------
    # Toggle for SLAM mapping mode.
    # -----------------------------
    # slam_toolbox (mapping) and Nav2's map_server+AMCL (navigation)
    # both publish to the global /map topic. Running both at once
    # means they fight over it - slam_toolbox republishes its own
    # partial, growing map every map_update_interval seconds and
    # stomps on map_server's static saved map. Default false here:
    # use slam:=true only while actively building/updating a map;
    # leave it false when you're about to bring up
    # nav2_bringup.launch.py for actual navigation.
    slam_arg = LaunchConfiguration('slam')
    declare_slam_cmd = DeclareLaunchArgument(
        'slam',
        default_value='false',
        description='Launch slam_toolbox in mapping mode. Set false '
                     'when using map_server+AMCL for navigation instead.',
    )
    # Default is tuned for the gamefield (lidar range capped for the ramps);
    # navigation/config/slam_toolbox_room.yaml is for mapping an ordinary room.
    slam_params_arg = LaunchConfiguration('slam_params_file')
    declare_slam_params_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(
            get_package_share_directory("navigation"), "config", "slam_toolbox.yaml"),
        description='slam_toolbox parameter file',
    )

    # -----------------------------
    # 1. Robot State Publisher (starts first)
    # -----------------------------
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(
                    get_package_share_directory("bringup"),
                    "launch",
                    "robot_state_publisher.launch.py",
                )
            ]
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'use_ros2_control': 'true',
            'sim_mode': 'false',
        }.items()
    )

    # -----------------------------
    # Controller Manager
    # -----------------------------
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="asterixbot",
        name="controller_manager",
        parameters=[
            os.path.join(
                get_package_share_directory("bringup"),
                "config",
                "my_controllers_real.yaml",
            )
        ],
        output="screen",
    )

    # -----------------------------
    # Hardware Controller Spawners
    # -----------------------------
    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_cont",
            "-c", "/asterixbot/controller_manager",
            "--controller-ros-args",
            "-r /asterixbot/diff_cont/cmd_vel:=/asterixbot/cmd_vel "
            # wheel odometry only - the EKF publishes the fused /asterixbot/odom
            "-r /asterixbot/diff_cont/odom:=/asterixbot/wheel_odom"
        ],
    )

    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_broad",
            "-c", "/asterixbot/controller_manager",
            "--controller-ros-args",
            "-r /joint_states:=/asterixbot/joint_states"
        ],
    )

    # -----------------------------
    # 2. LiDAR (starts after controller_manager comes up)
    # -----------------------------
    lidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        namespace='asterixbot',
        output='screen',
        # The A1 sometimes times out on its first connect (SL_RESULT_OPERATION_TIMEOUT)
        # and the node exits; a retry a moment later connects fine.
        respawn=True,
        respawn_delay=2.0,
        parameters=[{
            'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
            'serial_baudrate': 115200,
            'frame_id': 'laser_frame',
            'angle_compensate': True,
            'scan_mode': 'Standard'
        }]
    )

    # -----------------------------
    # 3. slam_toolbox (starts after lidar node comes up) - MAPPING ONLY,
    # only included at all when slam:=true is passed.
    # -----------------------------
    # Not slam_toolbox's own online_async_launch.py: that fires CONFIGURE the instant the
    # process starts and fails ("Failed to make transition 'TRANSITION_CONFIGURE'") on a
    # slow Raspberry Pi. slam_toolbox_robust.launch.py waits until the node is ready.
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("bringup"),
                "launch",
                "slam_toolbox_robust.launch.py",
            )
        ),
        launch_arguments={
            'slam_params_file': slam_params_arg,
            'use_sim_time': 'false',
        }.items(),
        condition=IfCondition(slam_arg),
    )

    # scan_level_filter for slam_toolbox (slam:=true). The lidar sees the chassis
    # ~0.2 m behind it in every scan; slam_toolbox 2.8 has no min_laser_range, so
    # on the raw scan it mapped the robot's own outline wherever it stood and the
    # costmaps then put the robot "inside walls". The filter blanks returns inside
    # the footprint (and trims floor hits on ramps); slam_toolbox.yaml reads its
    # output, /asterixbot/scan_level. Without SLAM, AMCL's launch starts it.
    scan_filter = Node(
        package="navigation",
        executable="scan_level_filter.py",
        name="scan_level_filter",
        namespace="asterixbot",
        output="screen",
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(slam_arg),
    )

    # -----------------------------
    # Event-based sequencing
    # -----------------------------
    # slam_toolbox starts alongside the lidar, not on the lidar's OnProcessStart:
    # the lidar respawns, and every respawn would start another slam_toolbox.
    # slam_toolbox's own IfCondition above makes it a no-op when slam:=false.
    start_lidar_after_controller_manager = RegisterEventHandler(
        OnProcessStart(
            target_action=controller_manager,
            on_start=[lidar_node, slam_toolbox],
        )
    )

    # MPU6050 -> /asterixbot/imu for the EKF (see ros2_control.xacro)
    imu_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "imu_broad",
            "-c", "/asterixbot/controller_manager",
            "--controller-ros-args",
            "-r /asterixbot/imu_broad/imu:=/asterixbot/imu"
        ],
    )

    # -----------------------------
    # EKF: wheel odometry + IMU -> odom -> base_footprint, /asterixbot/odom
    # -----------------------------
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                os.path.join(
                    get_package_share_directory("navigation"),
                    "launch",
                    "ekf.launch.py",
                )
            ]
        ),
        launch_arguments={"use_sim_time": "false"}.items(),
    )

    return LaunchDescription(
        [
            declare_slam_cmd,
            declare_slam_params_cmd,
            robot_state_publisher,
            controller_manager,
            diff_drive_spawner,
            joint_broad_spawner,
            imu_broad_spawner,
            ekf,
            scan_filter,
            start_lidar_after_controller_manager,
        ]
    )

    # -------LAUNCH COMMANDS--------
    # Mapping mode (build/update a map):
    #   ros2 launch bringup asterix_bringup.launch.py slam:=true
    #
    # Navigation mode (robot + lidar only, no SLAM):
    #   ros2 launch bringup asterix_bringup.launch.py
    #   (then, in a SEPARATE terminal, once that's stable:)
    #   ros2 launch navigation nav2_bringup.launch.py map:=<path/to/map.yaml>

    # -----TELEOP COMMAND------
    # ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/asterixbot/cmd_vel