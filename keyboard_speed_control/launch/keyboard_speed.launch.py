from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="limit",
                                  description="limit: 外部限速接口；override: 改写纵向控制指令"),
            DeclareLaunchArgument("initial_speed", default_value="3.0"),
            DeclareLaunchArgument("auto_speed_limit", default_value="20.0"),
            DeclareLaunchArgument("start_in_keyboard_mode", default_value="true"),
            DeclareLaunchArgument("enable_keyboard_stdin", default_value="true"),
            Node(
                package="keyboard_speed_control",
                executable="keyboard_speed_node",
                name="keyboard_speed_control",
                output="screen",
                parameters=[
                    {
                        "mode": LaunchConfiguration("mode"),
                        "initial_speed": LaunchConfiguration("initial_speed"),
                        "auto_speed_limit": LaunchConfiguration("auto_speed_limit"),
                        "start_in_keyboard_mode": LaunchConfiguration("start_in_keyboard_mode"),
                        "enable_keyboard_stdin": LaunchConfiguration("enable_keyboard_stdin"),
                    }
                ],
            ),
        ]
    )
