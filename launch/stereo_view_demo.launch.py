from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("server_ip", default_value="192.168.1.10"),
        DeclareLaunchArgument("local_ip", default_value=""),
        DeclareLaunchArgument("local_interface", default_value="usb0"),
        DeclareLaunchArgument("local_interface_static_ip", default_value=""),
        DeclareLaunchArgument("local_interface_static_prefix_len", default_value="24"),
        DeclareLaunchArgument("display_window_name", default_value="baton_mini_stereo_view_demo"),
        DeclareLaunchArgument("display_window_width", default_value="1280"),
        DeclareLaunchArgument("display_window_height", default_value="480"),
        DeclareLaunchArgument("enable_display", default_value="true"),
        DeclareLaunchArgument("loop_rate_hz", default_value="30.0"),
    ]

    node = Node(
        package="baton_mini_use_demo",
        executable="baton_mini_stereo_view_demo",
        name="baton_mini_stereo_view_demo",
        output="screen",
        parameters=[
            {
                "server_ip": LaunchConfiguration("server_ip"),
                "local_ip": LaunchConfiguration("local_ip"),
                "local_interface": LaunchConfiguration("local_interface"),
                "local_interface_static_ip": LaunchConfiguration("local_interface_static_ip"),
                "local_interface_static_prefix_len": LaunchConfiguration(
                    "local_interface_static_prefix_len"
                ),
                "display_window_name": LaunchConfiguration("display_window_name"),
                "display_window_width": LaunchConfiguration("display_window_width"),
                "display_window_height": LaunchConfiguration("display_window_height"),
                "enable_display": LaunchConfiguration("enable_display"),
                "loop_rate_hz": LaunchConfiguration("loop_rate_hz"),
            }
        ],
    )

    return LaunchDescription(arguments + [node])
