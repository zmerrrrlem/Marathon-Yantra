import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    world = LaunchConfiguration('world').perform(context)
    world_sdf = LaunchConfiguration('world_sdf').perform(context)
    auto_start = LaunchConfiguration('auto_start').perform(context).lower() == 'true'
    with_navigator = LaunchConfiguration('with_navigator').perform(context).lower() == 'true'
    with_head_tracker = LaunchConfiguration('with_head_tracker').perform(context).lower() == 'true'

    pkg_share = get_package_share_directory('yantra_arena_vision')
    config_file = os.path.join(pkg_share, 'config', 'dummy_marathon.yaml')

    if not world_sdf:
        world_sdf = os.path.join(
            get_package_share_directory('yantra_description'),
            'worlds',
            world + '.sdf',
        )

    actions = [
        Node(
            package='yantra_arena_vision',
            executable='dummy_arena_vision',
            name='dummy_arena_vision',
            parameters=[
                config_file,
                {
                    'use_sim_time': use_sim_time,
                    'world_sdf': world_sdf,
                    'gz_pose_topic': f'/world/{world}/dynamic_pose/info',
                },
            ],
            output='screen',
        )
    ]

    if with_navigator:
        actions.append(
            Node(
                package='yantra_arena_vision',
                executable='arena_navigator',
                name='arena_navigator',
                parameters=[
                    config_file,
                    {
                        'use_sim_time': use_sim_time,
                        'auto_start': auto_start,
                    },
                ],
                output='screen',
            )
        )

    if with_head_tracker:
        actions.append(
            Node(
                package='yantra_arena_vision',
                executable='head_tracker',
                name='head_tracker',
                parameters=[
                    config_file,
                    {
                        'use_sim_time': use_sim_time,
                    },
                ],
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use Gazebo simulation clock',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='fira_marathon',
            description='Gazebo world name (used for /world/<world>/dynamic_pose/info and default SDF)',
        ),
        DeclareLaunchArgument(
            'world_sdf',
            default_value='',
            description='Explicit path to arena SDF file (defaults to yantra_description/worlds/<world>.sdf)',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='false',
            description='Auto-start arena_navigator immediately on launch',
        ),
        DeclareLaunchArgument(
            'with_navigator',
            default_value='true',
            description='Launch arena_navigator alongside dummy_arena_vision',
        ),
        DeclareLaunchArgument(
            'with_head_tracker',
            default_value='true',
            description='Launch head_tracker alongside dummy_arena_vision',
        ),
        OpaqueFunction(function=_build_nodes),
    ])
