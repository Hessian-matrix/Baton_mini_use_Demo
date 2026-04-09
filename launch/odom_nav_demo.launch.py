from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    home_dir = EnvironmentVariable("HOME")

    arguments = [
        DeclareLaunchArgument("server_ip", default_value="192.168.1.10"),
        DeclareLaunchArgument("local_interface", default_value="usb0"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("odom_topic", default_value="/baton_mini_odom_nav_demo/odometry"),
        DeclareLaunchArgument("wheel_odom_topic", default_value="/odom"),
        DeclareLaunchArgument(
            "log_root_dir",
            default_value=PathJoinSubstitution([home_dir, ".ros", "baton_mini_odom_nav_demo_logs"]),
        ),
        DeclareLaunchArgument("linear_speed", default_value="0.15"),
        DeclareLaunchArgument("angular_speed", default_value="0.50"),
        DeclareLaunchArgument("min_linear_command_distance", default_value="0.02"),
        DeclareLaunchArgument("yaw_tolerance_deg", default_value="2.0"),
        DeclareLaunchArgument("command_timeout_sec", default_value="30.0"),
        DeclareLaunchArgument("enable_fast_odom_tcp", default_value="true"),
        DeclareLaunchArgument(
            "extrinsic_file_path",
            default_value=PathJoinSubstitution(
                [home_dir, ".ros", "baton_mini_odom_nav_demo", "extrinsic_2d.txt"]
            ),
        ),
        DeclareLaunchArgument("extrinsic_max_samples", default_value="400"),
        DeclareLaunchArgument("enable_terminal_control", default_value="true"),
        DeclareLaunchArgument("enable_csv_logging", default_value="true"),
        DeclareLaunchArgument("enable_console_debug_logging", default_value="false"),
    ]

    node = Node(
        package="baton_mini_use_demo",
        executable="baton_mini_odom_nav_demo",
        name="baton_mini_odom_nav_demo",
        output="screen",
        parameters=[
            {
                "server_ip": LaunchConfiguration("server_ip"),
                "local_interface": LaunchConfiguration("local_interface"),
                "cmd_vel_topic": LaunchConfiguration("cmd_vel_topic"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "wheel_odom_topic": LaunchConfiguration("wheel_odom_topic"),
                "log_root_dir": LaunchConfiguration("log_root_dir"),
                "linear_speed": LaunchConfiguration("linear_speed"),
                "angular_speed": LaunchConfiguration("angular_speed"),
                "min_linear_command_distance": LaunchConfiguration(
                    "min_linear_command_distance"
                ),
                "yaw_tolerance_deg": LaunchConfiguration("yaw_tolerance_deg"),
                "command_timeout_sec": LaunchConfiguration("command_timeout_sec"),
                "enable_fast_odom_tcp": LaunchConfiguration("enable_fast_odom_tcp"),
                "extrinsic_file_path": LaunchConfiguration("extrinsic_file_path"),
                "extrinsic_max_samples": LaunchConfiguration("extrinsic_max_samples"),
                "enable_terminal_control": LaunchConfiguration("enable_terminal_control"),
                "enable_csv_logging": LaunchConfiguration("enable_csv_logging"),
                "enable_console_debug_logging": LaunchConfiguration(
                    "enable_console_debug_logging"
                ),
            }
        ],
    )

    return LaunchDescription(arguments + [node])
