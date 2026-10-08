import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # -----------------------------
    # Robot State Publisher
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
            # Selects the real-robot <ros2_control> block in
            # ros2_control.xacro (Arduino/L298 via robot_2_hardware)
            # instead of GazeboSimSystem.
            'sim_mode': 'false',
        }.items()
    )

    # -----------------------------
    # Controller Manager
    # -----------------------------
    # Unlike sim (where gz_ros2_control runs controller_manager as part
    # of the Gazebo plugin), the real robot needs its own
    # ros2_control_node process reading robot_description from the
    # topic robot_state_publisher publishes, and its own real-robot
    # controller params (use_sim_time: false, unlike my_controllers.yaml
    # which is sim-only and hardcodes use_sim_time: true throughout).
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
    # Same remap pattern as launch_sim.launch.py so teleop and any tools
    # that publish to /asterixbot/cmd_vel or read /asterixbot/odom work
    # identically whether the robot is real or simulated.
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
            # NOTE: no /tf or /tf_static remap - see launch_sim.launch.py
            # for why (global tf tree must not be split).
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
            robot_state_publisher,
            controller_manager,
            diff_drive_spawner,
            joint_broad_spawner,
            imu_broad_spawner,
            ekf,
        ]
    )

    #-------LAUNCH COMMAND--------
    # ros2 launch bringup launch_robot.launch.py

    #-----TELEOP COMMAND------
    # Same topic as sim, thanks to the cmd_vel remap above:
    # ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/asterixbot/cmd_vel

    #--------tailscale commands on the PI---------
    #export ROS_DOMAIN_ID=0
    #export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    #export ROS_STATIC_PEERS=100.98.167.30
    #launch

    #--------tailscale commands on the WSL2---------
    #export ROS_DOMAIN_ID=0
    #export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    #export ROS_STATIC_PEERS=100.111.115.9
    #picocom -b 57600 /dev/ttyUSB_ARDUINO
    #ls -l /dev/ttyUSB_ARDUINO
    #ros2 control list_controllers -c /asterixbot/controller_manager
    #ros2 control list_hardware_components -c /asterixbot/controller_manager
    #vcgencmd get_throttled
    #vcgencmd pmic_read_adc