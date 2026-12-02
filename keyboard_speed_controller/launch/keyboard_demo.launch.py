"""一键组合 demo：Autoware 仿真 + 自定义 RViz。

注意：键盘控速节点（C++）**不在本 launch 内启动**——ROS 2 launch 的 Node action
会把子进程 stdin 重定向为 pipe，导致 stdin 不是 TTY、键盘线程直接 return。
正确做法是在 tmux **另开一个窗口**前台启动键盘节点，让它继承窗口的 PTY：

  # tmux window 1：Autoware 仿真 + RViz（本 launch）
  ros2 launch keyboard_speed_controller keyboard_demo.launch.py \\
      map_path:=/home/aw/autoware_data/maps/sample-map-planning mode:=limit

  # tmux window 2：键盘控速节点（有真正 TTY，按键才能生效）
  source /opt/autoware/setup.bash
  source /home/aw/ws/autoware/install/setup.bash
  ros2 run keyboard_speed_controller keyboard_speed_controller_node \\
      --ros-args -p mode:=limit -p initial_speed:=3.0

override 模式额外需要：把 vehicle_cmd_gate 的 input/control_cmd 重映射到
/keyboard/merged_control_cmd（详见部署文档）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_path = LaunchConfiguration("map_path")
    mode = LaunchConfiguration("mode")

    # 1) Autoware 仿真栈（rviz:=false，我们自己起自定义 RViz，规避官方 rviz_respawn）
    autoware_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            os.path.join(get_package_share_directory("autoware_launch"),
                         "launch", "planning_simulator.launch.xml")
        ),
        launch_arguments={
            "map_path": map_path,
            "vehicle_model": "sample_vehicle",
            "sensor_model": "sample_sensor_kit",
            "rviz": "false",
            # 注意：不要传 use_sim_time:=true。planning_simulator 默认走墙上时钟，
            # 强制 sim_time 会让 110 个节点等无人发布的 /clock 而全部冻结。
        }.items(),
    )

    # 2) 自定义 RViz（最简配置）
    rviz_config = os.path.join(
        get_package_share_directory("keyboard_speed_controller"),
        "config", "keyboard_demo.rviz",
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
        # 把 Qt/QSettings 配置目录指向 bind mount，让面板布局（rviz2.conf）
        # 在容器重建后仍然保留。宿主机对应 ~/.cache/awtest/ws/.config/rviz2
        additional_env={"XDG_CONFIG_HOME": "/home/aw/ws/.config"},
        # VehicleModel 显示需要 vehicle_info 参数，否则会报
        # "Failed to get vehicle_info: wheel_radius must be initialized" 且车模型不显示
        parameters=[{
            "wheel_radius": 0.383,
            "wheel_width": 0.235,
            "wheel_base": 2.79,
            "wheel_tread": 1.64,
            "front_overhang": 1.0,
            "rear_overhang": 1.1,
            "left_overhang": 0.128,
            "right_overhang": 0.128,
            "vehicle_height": 2.5,
            "max_steer_angle": 0.7,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("map_path", description="地图目录路径"),
        DeclareLaunchArgument("mode", default_value="limit",
                              description="limit / override"),
        autoware_launch,
        rviz_node,
    ])
