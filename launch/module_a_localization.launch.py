"""ROS 2 launch file for GreenSwip AutoNav Module A (Localization & TF)."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    """Launch mock sensors, covariance adapter, base_link->imu_link TF, and EKF."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    workspace_root = os.path.abspath(os.path.join(launch_dir, '..'))
    mock_sensors_script = os.path.join(workspace_root, 'mock_sensors.py')
    adapter_script = os.path.join(workspace_root, 'src', 'localization', 'sensor_covariance_adapter.py')
    ekf_config_file = os.path.join(workspace_root, 'config', 'ekf_corrected.yaml')

    mock_sensors_proc = ExecuteProcess(
        cmd=['python3', mock_sensors_script],
        output='screen',
    )

    covariance_adapter_proc = ExecuteProcess(
        cmd=['python3', adapter_script],
        output='screen',
    )

    # mock_sensors.py publishes base_footprint -> base_link (z=0.15),
    # and publishes /imu/data in frame 'imu_link' with no TF.
    # Connect imu_link to base_link with an identity static transform.
    imu_static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_link_static_tf_pub',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu_link',
        ],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_file],
        output='screen',
    )

    return LaunchDescription([
        imu_static_tf_node,
        mock_sensors_proc,
        covariance_adapter_proc,
        ekf_node,
    ])
