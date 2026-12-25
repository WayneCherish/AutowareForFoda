"""Launch file for hil_gateway node.

Bridges Docker-side ROS2 topics (rtk_nav / planning) to UDP for the Orin
lower computer (hil_orin). Optionally mirrors every outbound datagram to a
comparison tap (hil_compare_hub) so the NUC can compare Docker vs Orin
without competing for Orin's control socket.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    target_ip = LaunchConfiguration('target_ip')
    target_port = LaunchConfiguration('target_port')
    mirror_ip = LaunchConfiguration('mirror_ip')
    mirror_port = LaunchConfiguration('mirror_port')

    return LaunchDescription([
        DeclareLaunchArgument('target_ip', default_value='192.168.100.2',
                              description='Orin IP for the HiL UDP bridge'),
        DeclareLaunchArgument('target_port', default_value='5500',
                              description='Orin UDP port for the HiL bridge'),
        DeclareLaunchArgument('mirror_ip', default_value='',
                              description='Comparison mirror endpoint IP (empty = disabled)'),
        DeclareLaunchArgument('mirror_port', default_value='5503',
                              description='Comparison mirror UDP port (hil_compare_hub)'),
        Node(
            package='hil_gateway',
            executable='hil_gateway_node',
            name='hil_gateway',
            output='screen',
            parameters=[{
                'target_ip': target_ip,
                'target_port': target_port,
                'source_id': 1,
                'global_traj_resend_hz': 0.2,
                'enable_map_request_server': True,
                'mirror_ip': mirror_ip,
                'mirror_port': mirror_port,
            }],
        ),
    ])
