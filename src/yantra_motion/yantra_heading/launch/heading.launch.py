"""Start heading_controller between the operator/mission command and quintic_walk."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    default_config = PathJoinSubstitution([
        FindPackageShare('yantra_heading'),
        'config', 'modes', ['heading_', mode, '.yaml'],
    ])
    config = LaunchConfiguration('config')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'mode', default_value='marathon',
            choices=['marathon', 'sprint'],
            description='Heading tuning mode: marathon or sprint'),
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='yantra_heading',
            executable='heading_controller',
            name='heading_controller',
            output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}],
        ),
    ])
