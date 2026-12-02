"""独立启动键盘控速节点（C++ 版）。

用法：
  ros2 launch keyboard_speed_controller keyboard_speed_controller.launch.py mode:=limit
  ros2 launch keyboard_speed_controller keyboard_speed_controller.launch.py mode:=override
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    enable_keyboard = LaunchConfiguration("enable_keyboard")

    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="limit",
                              description="limit=外部限速；override=改写纵向控制指令"),
        DeclareLaunchArgument("enable_keyboard", default_value="true",
                              description="是否启用 stdin 键盘（launch 后台跑时无 TTY 会自动禁用）"),

        Node(
            package="keyboard_speed_controller",
            executable="keyboard_speed_controller_node",
            name="keyboard_speed_controller",
            output="screen",
            parameters=[{
                "mode": mode,
                "enable_keyboard_stdin": enable_keyboard,
            }],
            # 键盘节点要接 stdin，必须在前台终端继承 TTY
            emulate_tty=True,
        ),
    ])
