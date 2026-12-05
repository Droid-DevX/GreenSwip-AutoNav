"""ROS 2 launch file for GreenSwip AutoNav Module B (Perception-to-Control)."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch vision_control_node with configurable video path."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_root = os.path.abspath(os.path.join(launch_dir, '..'))
    default_video = os.path.join(workspace_root, 'sample_path.mp4')
    node_script = os.path.join(workspace_root, 'src', 'perception', 'vision_control_node.py')

    video_arg = DeclareLaunchArgument(
        'video_path',
        default_value=default_video,
        description='Path to input video file or camera stream.',
    )

    vision_node = Node(
        executable='python3',
        name='vision_control_node',
        arguments=[
            node_script,
            '--ros-args',
            '-p',
            ['video_path:=', LaunchConfiguration('video_path')],
        ],
        output='screen',
    )

    return LaunchDescription([
        video_arg,
        vision_node,
    ])
