#!/usr/bin/env python3
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    module_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mock_sensors = os.path.join(module_dir, 'mock_sensors.py')
    ekf_config = os.path.join(module_dir, 'config', 'ekf_fixed.yaml')

    mock_sensor_node = ExecuteProcess(
        cmd=['python3', mock_sensors],
        output='screen',
    )

    imu_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_link_static_tf',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu_link',
        ],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config],
        output='screen',
    )

    return LaunchDescription([
        mock_sensor_node,
        imu_tf_node,
        ekf_node,
    ])
