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
    pose_target_ip = LaunchConfiguration('pose_target_ip')
    pose_target_port = LaunchConfiguration('pose_target_port')
    mirror_ip = LaunchConfiguration('mirror_ip')
    mirror_port = LaunchConfiguration('mirror_port')
    state_mirror_hz = LaunchConfiguration('state_mirror_hz')

    return LaunchDescription([
        DeclareLaunchArgument('target_ip', default_value='192.168.100.2',
                              description='Orin IP for the HiL UDP bridge'),
        DeclareLaunchArgument('target_port', default_value='5600',
                              description='Orin UDP port for the HiL bridge'),
        DeclareLaunchArgument('pose_target_ip', default_value='',
                              description='Orin IP for POSE_CMD; empty uses target_ip'),
        DeclareLaunchArgument('pose_target_port', default_value='',
                              description='Orin UDP port for POSE_CMD; empty uses target_port'),
        DeclareLaunchArgument('mirror_ip', default_value='',
                              description='Comparison mirror endpoint IP (empty = disabled)'),
        DeclareLaunchArgument('mirror_port', default_value='5603',
                              description='Comparison mirror UDP port (hil_compare_hub)'),
        DeclareLaunchArgument('map_request_port', default_value='5601',
                              description='Docker MAP_REQUEST server UDP port (Orin sends MAP_REQUEST here)'),
        DeclareLaunchArgument('enable_map_request_server', default_value='false',
                              description='Opt in to Docker MAP_REQUEST service; disabled when Map Editor owns this port'),
        DeclareLaunchArgument('state_mirror_hz', default_value='50.0',
                              description='Docker reference VEHICLE_STATE mirror rate; 0 disables rate limiting'),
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
                'pose_target_ip': pose_target_ip,
                'pose_target_port': pose_target_port,
                'source_id': 1,
                'global_traj_resend_hz': LaunchConfiguration('global_traj_resend_hz'),
                'enable_map_request_server': LaunchConfiguration('enable_map_request_server'),
                'mirror_ip': mirror_ip,
                'map_request_port': LaunchConfiguration('map_request_port'),
                'mirror_port': mirror_port,
                'state_mirror_hz': state_mirror_hz,
            }],
        ),
    ])
