from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot",
            default_value="openarmx",
            description="Config filename stem under the package config directory (default: openarmx)",
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value="",
            description="Absolute YAML path; takes precedence over robot",
        ),
        DeclareLaunchArgument(
            "arm_selection",
            default_value="both",
            choices=["both", "left", "right"],
            description="Which arm(s) to publish commands for: both, left, or right",
        ),
        DeclareLaunchArgument(
            "publish_gripper",
            default_value="true",
            description="Enable or disable J8 gripper output (set false for bare-flange arms)",
        ),
        DeclareLaunchArgument(
            "gripper_mode",
            default_value="auto",
            choices=["auto", "topic", "action", "none"],
            description="Gripper backend selection: auto (topic->action->skip), topic, action, or none",
        ),
        DeclareLaunchArgument("publish_rate_hz", default_value="250.0"),
        DeclareLaunchArgument("gripper_rate_hz", default_value="50.0"),
        DeclareLaunchArgument("startup_ramp_sec", default_value="3.0"),
        DeclareLaunchArgument("use_hampel", default_value="false"),
        DeclareLaunchArgument(
            "connection",
            default_value="usb",
            choices=["usb", "wifi"],
            description="KER transport: usb (default) or wifi",
        ),
        DeclareLaunchArgument(
            "wifi_host",
            default_value="openarm-ker.local",
            description="KER Wi-Fi hostname or IPv4 address",
        ),
        DeclareLaunchArgument("wifi_port", default_value="19090"),
        DeclareLaunchArgument("wifi_connect_timeout", default_value="3.0"),
        DeclareLaunchArgument("wifi_socket_timeout", default_value="0.02"),
        DeclareLaunchArgument("wifi_diagnostics_period", default_value="5.0"),
        DeclareLaunchArgument("namespace", default_value=""),
        Node(
            package="openarmx_teleop_ker",
            executable="openarmx_teleop_ker",
            name="openarmx_teleop_ker",
            namespace=LaunchConfiguration("namespace"),
            output="screen",
            parameters=[{
                "robot": LaunchConfiguration("robot"),
                "config_file": LaunchConfiguration("config_file"),
                "arm_selection": LaunchConfiguration("arm_selection"),
                "publish_gripper": LaunchConfiguration("publish_gripper"),
                "gripper_mode": LaunchConfiguration("gripper_mode"),
                "publish_rate_hz": LaunchConfiguration("publish_rate_hz"),
                "gripper_rate_hz": LaunchConfiguration("gripper_rate_hz"),
                "startup_ramp_sec": LaunchConfiguration("startup_ramp_sec"),
                "use_hampel": LaunchConfiguration("use_hampel"),
                "connection": LaunchConfiguration("connection"),
                "wifi_host": LaunchConfiguration("wifi_host"),
                "wifi_port": LaunchConfiguration("wifi_port"),
                "wifi_connect_timeout": LaunchConfiguration("wifi_connect_timeout"),
                "wifi_socket_timeout": LaunchConfiguration("wifi_socket_timeout"),
                "wifi_diagnostics_period": LaunchConfiguration("wifi_diagnostics_period"),
            }],
        ),
    ])
