"""ROS 2 launch file for GreenSwip AutoNav Module C (Mock Nav2 Server & Commander)."""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Launch mock_nav2_server and optionally nav2_commander_task."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_root = os.path.abspath(os.path.join(launch_dir, '..'))
    mock_server_script = os.path.join(workspace_root, 'src', 'navigation', 'mock_nav2_server.py')
    commander_script = os.path.join(workspace_root, 'src', 'navigation', 'nav2_commander_task.py')
    rviz_config = os.path.join(workspace_root, 'config', 'nav2_module_c.rviz')

    run_commander_arg = DeclareLaunchArgument(
        'run_commander',
        default_value='true',
        description='Whether to automatically start nav2_commander_task.py.',
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Whether to launch RViz2 with config/nav2_module_c.rviz.',
    )

    mock_server_node = Node(
        executable='python3',
        name='mock_nav2_server',
        arguments=[mock_server_script],
        output='screen',
    )

    commander_proc = ExecuteProcess(
        cmd=['python3', commander_script],
        output='screen',
        condition=IfCondition(LaunchConfiguration('run_commander')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        run_commander_arg,
        use_rviz_arg,
        mock_server_node,
        commander_proc,
        rviz_node,
    ])
