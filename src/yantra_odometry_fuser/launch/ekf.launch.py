"""Launch the robot_localization EKF that fuses walk odometry and IMU.

The EKF publishes /odometry/filtered. It does NOT publish the odom -> base_link
transform; quintic_walk owns that transform in this stack.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('yantra_odometry_fuser'), 'config', 'ekf.yaml')

    config_arg = DeclareLaunchArgument(
        'ekf_config', default_value=default_config,
        description='Path to the robot_localization EKF parameter file')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (clock) time')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_config'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription([
        config_arg,
        use_sim_time_arg,
        ekf_node,
    ])
