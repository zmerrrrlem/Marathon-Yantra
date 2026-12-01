from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['sprint', 'marathon'],
        description='Walking mode: sprint or marathon')
    walk_package_arg = DeclareLaunchArgument(
        'walk_package', default_value='quintic_walk',
        description='The walking package to use (e.g. quintic_walk, cubic_walk, b_splines_walk)')

    return LaunchDescription([
        mode_arg,
        walk_package_arg,
        Node(
            package='param_manager',
            executable='param_manager',
            name='param_manager',
            output='screen',
            parameters=[{
                'walk_package': LaunchConfiguration('walk_package'),
                'yaml_file': PathJoinSubstitution([
                    'config', 'modes', mode, 'walking.yaml',
                ]),
            }]
        ),
    ])
