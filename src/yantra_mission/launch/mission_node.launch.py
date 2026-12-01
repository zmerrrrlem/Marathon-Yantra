"""Launch the YAML mission sequencer."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    default_mission = PathJoinSubstitution([
        FindPackageShare('yantra_mission'),
        'config', 'modes', ['mission_', mode, '.yaml'],
    ])

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['marathon', 'sprint'],
        description='Mission mode: marathon (resume after fall) or sprint (stop on fall)')
    mission_file_arg = DeclareLaunchArgument(
        'mission_file', default_value=default_mission,
        description='Path to the mission YAML file')
    auto_start_arg = DeclareLaunchArgument(
        'auto_start', default_value='false',
        description='Start the mission immediately on launch')
    use_heading_arg = DeclareLaunchArgument(
        'use_heading', default_value='true',
        description='yantra_heading is running (required for turn steps)')
    cmd_topic_arg = DeclareLaunchArgument(
        'cmd_topic', default_value='/cmd_vel_raw',
        description='Velocity command topic (/cmd_vel_raw with heading enabled)')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (clock) time')

    return LaunchDescription([
        mode_arg,
        mission_file_arg,
        auto_start_arg,
        use_heading_arg,
        cmd_topic_arg,
        use_sim_time_arg,

        Node(
            package='yantra_mission',
            executable='mission_node',
            name='mission_node',
            output='screen',
            parameters=[{
                'mission_file': LaunchConfiguration('mission_file'),
                'auto_start': LaunchConfiguration('auto_start'),
                'use_heading': LaunchConfiguration('use_heading'),
                'cmd_topic': LaunchConfiguration('cmd_topic'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'mode': LaunchConfiguration('mode'),
            }],
        ),
    ])
