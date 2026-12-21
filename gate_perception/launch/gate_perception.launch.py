#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""闸机感知节点 launch（Python 原型）。

用法：
  ros2 launch gate_perception gate_perception.launch.py \
    model_path:=/path/to/best.pt image_topic:=/sensing/camera/front/image_raw
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "model_path", description="训练产出的模型路径（.pt 或 .onnx）"),
        DeclareLaunchArgument(
            "image_topic", default_value="/gate/perception/image_in",
            description="前视摄像头图像话题"),
        DeclareLaunchArgument(
            "gate_open_topic", default_value="/gate/open",
            description="放行话题（与 rtk_waypoint_follower 一致）"),
        DeclareLaunchArgument(
            "confirm_frames", default_value="5",
            description="状态翻转需连续一致的帧数"),
        DeclareLaunchArgument(
            "min_confidence", default_value="0.5",
            description="单帧最低置信度"),
        DeclareLaunchArgument(
            "publish_debug_image", default_value="true",
            description="是否发布检测框叠加图"),
        DeclareLaunchArgument(
            "class_names",
            default_value="['gate_left_open','gate_left_closed',"
                         "'gate_right_open','gate_right_closed']",
            description="类别名（顺序须与训练数据一致）"),
        Node(
            package="gate_perception",
            executable="gate_detector_node.py",
            name="gate_detector",
            output="screen",
            parameters=[{
                "model_path": LaunchConfiguration("model_path"),
                "image_topic": LaunchConfiguration("image_topic"),
                "gate_open_topic": LaunchConfiguration("gate_open_topic"),
                "confirm_frames": LaunchConfiguration("confirm_frames"),
                "min_confidence": LaunchConfiguration("min_confidence"),
                "publish_debug_image": LaunchConfiguration("publish_debug_image"),
                "class_names": LaunchConfiguration("class_names"),
            }],
        ),
    ])
