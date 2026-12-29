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
        DeclareLaunchArgument('target_port', default_value='5600',
                              description='Orin UDP port for the HiL bridge'),
        DeclareLaunchArgument('mirror_ip', default_value='',
                              description='Comparison mirror endpoint IP (empty = disabled)'),
        DeclareLaunchArgument('mirror_port', default_value='5603',
                              description='Comparison mirror UDP port (hil_compare_hub)'),
        DeclareLaunchArgument('map_request_port', default_value='5601',
                              description='Docker MAP_REQUEST server UDP port (Orin sends MAP_REQUEST here)'),
        DeclareLaunchArgument('global_traj_resend_hz', default_value='0.033',
                              description='GLOBAL_TRAJ resend frequency (Hz). Default 0.033 = once per 30s. '
                                          'Reduce from 0.2 (5s) to avoid overwhelming Orin socket buffer.'),
        Node(
            package='hil_gateway',
            executable='hil_gateway_node',
            name='hil_gateway',
            output='screen',
            parameters=[{
                'target_ip': target_ip,
                'target_port': target_port,
                'source_id': 1,
                'global_traj_resend_hz': LaunchConfiguration('global_traj_resend_hz'),
                'enable_map_request_server': True,
                'mirror_ip': mirror_ip,
                'map_request_port': LaunchConfiguration('map_request_port'),
                'mirror_port': mirror_port,
            }],
        ),
    ])
