"""Launch file for hil_gateway node."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='hil_gateway',
            executable='hil_gateway_node',
            name='hil_gateway',
            output='screen',
            parameters=[{
                'target_ip': '172.16.21.112',
                'target_port': 5050,
                'source_id': 1,
            }],
        ),
    ])
