# This launch file brings up the physical d_hospital, raspberry pi camera v1.3,
# RPLIDAR A1 and also integrates ros2_control, twist_mux, robot_localization
# and joystick control

# File adapted from https://automaticaddison.com

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch.event_handlers import OnProcessStart

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Set the path to different files and folders
    pkg_path = FindPackageShare(package="minihema_launch").find("minihema_launch")
    pkg_description = FindPackageShare(package="d_hospital_description").find(
        "d_hospital_description"
    )
    pkg_teleop = FindPackageShare(package="d_hospital_teleop").find("d_hospital_teleop")
    pkg_navigation = FindPackageShare(package="d_hospital_navigation2").find(
        "d_hospital_navigation2"
    )

    controller_params_file = os.path.join(pkg_path, "config/controllers.yaml")
    twist_mux_params_file = os.path.join(pkg_teleop, "config/twist_mux.yaml")
    ekf_params_file = os.path.join(pkg_navigation, "config/ekf.yaml")

    xacro_file = os.path.join(pkg_description, "urdf", "d_hospital.xacro")

    # Launch configuration variables
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_ros2_control = LaunchConfiguration("use_ros2_control")
    use_robot_localization = LaunchConfiguration("use_robot_localization")
    hardware_log_level = LaunchConfiguration("hardware_log_level")
    use_yaw_hold = LaunchConfiguration("use_yaw_hold")

    # Declare the launch arguments
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_use_ros2_control_cmd = DeclareLaunchArgument(
        name="use_ros2_control",
        default_value="True",
        description="Use ros2_control if true",
    )

    declare_use_robot_localization_cmd = DeclareLaunchArgument(
        name="use_robot_localization",
        default_value="True",
        description="Use robot_localization package if true",
    )

    declare_hardware_log_level_cmd = DeclareLaunchArgument(
        name="hardware_log_level",
        default_value="info",
        description="Log level of the motor hardware interface; 'debug' prints the wheel speed "
        "controller state (target, measured speed, duty, integral) every second",
    )

    declare_use_yaw_hold_cmd = DeclareLaunchArgument(
        name="use_yaw_hold",
        default_value="True",
        description="Hold the heading with the IMU between twist_mux and diff_controller "
        "(minihema_launch/yaw_hold.py); False sends twist_mux straight to the controller",
    )

    # -----------------------------------------------------------------
    # FIX: build robot_description ONCE, in this process, via xacro.
    # This is a Command substitution that runs `xacro <file>` and captures
    # stdout. It has NO dependency on any other node being alive or
    # discoverable, so it can never race against robot_state_publisher
    # startup -- unlike `ros2 param get ... robot_state_publisher ...`,
    # which requires that node to already be up and visible on the ROS
    # graph, which was the root cause of the "Node not found" crash.
    # -----------------------------------------------------------------
    robot_description_content = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )
    robot_description = {"robot_description": robot_description_content}

    # Start robot state publisher directly (no longer via include, since we
    # now own robot_description here and want to hand it the same value
    # controller_manager gets). If robot_hospital.py does other useful setup
    # (e.g. static transforms), keep the include for that and just add
    # `parameters` override here, or merge as appropriate for your setup.
    start_robot_state_publisher_cmd = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time},
        ],
    )

    # Launch controller manager -- reuses the SAME robot_description dict,
    # so both nodes agree and neither has to query the other.
    start_controller_manager_cmd = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[robot_description, controller_params_file],
        arguments=["--ros-args", "--log-level", ["MinihemaHardware:=", hardware_log_level]],
    )

    # Spawn diff_controller
    start_diff_controller_cmd = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_controller", "--controller-manager", "/controller_manager"],
    )

    # Spawn joint_state_broadcaser
    start_joint_broadcaster_cmd = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Spawn imu_sensor_broadcaster
    start_imu_broadcaster_cmd = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Delayed controller manager action
    # A short delay is still reasonable here to let robot_state_publisher
    # finish initializing, but it is no longer load-bearing for correctness
    # -- controller_manager already has its own copy of robot_description
    # and does not need to discover robot_state_publisher on the graph.
    start_delayed_controller_manager = TimerAction(
        period=2.0, actions=[start_controller_manager_cmd]
    )

    # Delayed diff_drive_spawner action
    start_delayed_diff_drive_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=start_controller_manager_cmd,
            on_start=[start_diff_controller_cmd],
        )
    )

    # Delayed joint_broadcaster_spawner action
    start_delayed_joint_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=start_controller_manager_cmd,
            on_start=[start_joint_broadcaster_cmd],
        )
    )

    # Delayed imu_broadcaster_spawner action
    start_delayed_imu_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=start_controller_manager_cmd,
            on_start=[start_imu_broadcaster_cmd],
        )
    )

    # Start robot localization using an Extended Kalman Filter
    start_robot_localization_cmd = Node(
        condition=IfCondition(use_robot_localization),
        package="robot_localization",
        executable="ekf_node",
        parameters=[ekf_params_file],
        remappings=[("/odometry/filtered", "/odom")],
    )

    # Start joystick node
    start_joystick_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(pkg_teleop, "launch", "joystick_launch.py")]
        )
    )

    # Start rplidar node
    start_rplidar_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(pkg_path, "launch", "rplidar_launch.py")]
        )
    )

    # Start camera node
    #start_camera_cmd = IncludeLaunchDescription(
    #    PythonLaunchDescriptionSource(
    #        [os.path.join(pkg_path, "launch", "camera_launch.py")]
    #    )
    #)

    # Start twist mux. With the yaw hold, twist_mux -> /cmd_vel_mux -> yaw_hold -> controller
    start_twist_mux_cmd = Node(
        condition=UnlessCondition(use_yaw_hold),
        package="twist_mux",
        executable="twist_mux",
        parameters=[twist_mux_params_file],
        remappings=[("/cmd_vel_out", "/diff_controller/cmd_vel_unstamped")],
    )
    start_twist_mux_yaw_hold_cmd = Node(
        condition=IfCondition(use_yaw_hold),
        package="twist_mux",
        executable="twist_mux",
        parameters=[twist_mux_params_file],
        remappings=[("/cmd_vel_out", "/cmd_vel_mux")],
    )

    # Heading hold with the IMU (gains validated on the floor on 2026-12-14)
    start_yaw_hold_cmd = Node(
        condition=IfCondition(use_yaw_hold),
        package="minihema_launch",
        executable="yaw_hold.py",
        name="yaw_hold",
        output="screen",
        parameters=[{"kp": 1.0, "ki": 1.0, "limit": 0.25,
                     "controller_config": controller_params_file}],
        remappings=[("~/cmd_vel_in", "/cmd_vel_mux"),
                    ("~/cmd_vel_out", "/diff_controller/cmd_vel_unstamped")],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_ros2_control_cmd)
    ld.add_action(declare_use_robot_localization_cmd)
    ld.add_action(declare_hardware_log_level_cmd)
    ld.add_action(declare_use_yaw_hold_cmd)

    # Add any actions
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_delayed_controller_manager)
    ld.add_action(start_delayed_diff_drive_spawner)
    ld.add_action(start_delayed_joint_broadcaster_spawner)
    ld.add_action(start_delayed_imu_broadcaster_spawner)
    ld.add_action(start_robot_localization_cmd)
    ld.add_action(start_joystick_cmd)
    ld.add_action(start_rplidar_cmd)
    #ld.add_action(start_camera_cmd)
    ld.add_action(start_twist_mux_cmd)
    ld.add_action(start_twist_mux_yaw_hold_cmd)
    ld.add_action(start_yaw_hold_cmd)

    return ld