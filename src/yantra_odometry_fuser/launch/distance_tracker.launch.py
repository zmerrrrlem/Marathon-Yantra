"""Launch the cumulative distance tracker."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    target_distance_arg = DeclareLaunchArgument(
        'target_distance', default_value='400.0',
        description='Marathon target distance in metres')
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic', default_value='/odometry/filtered',
        description='Preferred odometry source')
    fallback_odom_topic_arg = DeclareLaunchArgument(
        'fallback_odom_topic', default_value='/walk_engine_odometry',
        description='Odometry source used when the preferred one is silent')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (clock) time')

    return LaunchDescription([
        target_distance_arg,
        odom_topic_arg,
        fallback_odom_topic_arg,
        use_sim_time_arg,

        Node(
            package='yantra_odometry_fuser',
            executable='distance_tracker',
            name='distance_tracker',
            output='screen',
            parameters=[{
                'target_distance': LaunchConfiguration('target_distance'),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'fallback_odom_topic': LaunchConfiguration('fallback_odom_topic'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])
