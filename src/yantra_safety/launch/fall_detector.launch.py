"""Launch file for fall detection and autonomous get-up recovery nodes."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mode = LaunchConfiguration('mode')

    def mode_default(sprint_value, marathon_value):
        return PythonExpression([
            "'", sprint_value, "' if '", mode,
            "' == 'sprint' else '", marathon_value, "'",
        ])

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['sprint', 'marathon'],
        description='Fall-detection mode: sprint (looser) or marathon')
    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='/imu_sensor_broadcaster/imu',
        description='IMU topic to subscribe to'
    )

    tilt_warn_arg = DeclareLaunchArgument(
        'tilt_warn_deg',
        default_value=mode_default('35.0', '30.0'),
        description='Tilt warning threshold in degrees (UPRIGHT/FALLING boundary)'
    )

    tilt_fall_arg = DeclareLaunchArgument(
        'tilt_fall_deg',
        default_value=mode_default('50.0', '45.0'),
        description='Fall detection threshold in degrees'
    )

    tilt_fallen_arg = DeclareLaunchArgument(
        'tilt_fallen_deg',
        default_value=mode_default('75.0', '70.0'),
        description='Fallen detection threshold in degrees'
    )

    gyro_fall_arg = DeclareLaunchArgument(
        'gyro_fall_rads',
        default_value='4.0',
        description='Gyro magnitude threshold in rad/s'
    )

    confirm_time_arg = DeclareLaunchArgument(
        'confirm_time',
        default_value='0.05',
        description='Minimum time in FALLING state before publishing FALLING (seconds)'
    )

    recover_time_arg = DeclareLaunchArgument(
        'recover_time',
        default_value='2.0',
        description='Minimum time tilt < warn before recovering (seconds)'
    )

    enabled_arg = DeclareLaunchArgument(
        'enabled',
        default_value='True',
        description='Whether fall detection is enabled'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (clock) time'
    )

    auto_getup_arg = DeclareLaunchArgument(
        'auto_getup',
        default_value=mode_default('false', 'true'),
        description='Automatically transition FALLEN -> GETTING_UP (off in sprint, on in marathon)'
    )

    return LaunchDescription([
        mode_arg,
        imu_topic_arg,
        tilt_warn_arg,
        tilt_fall_arg,
        tilt_fallen_arg,
        gyro_fall_arg,
        confirm_time_arg,
        recover_time_arg,
        enabled_arg,
        use_sim_time_arg,
        auto_getup_arg,

        Node(
            package='yantra_safety',
            executable='fall_detector',
            name='fall_detector',
            output='screen',
            parameters=[{
                'imu_topic': LaunchConfiguration('imu_topic'),
                'tilt_warn_deg': LaunchConfiguration('tilt_warn_deg'),
                'tilt_fall_deg': LaunchConfiguration('tilt_fall_deg'),
                'tilt_fallen_deg': LaunchConfiguration('tilt_fallen_deg'),
                'gyro_fall_rads': LaunchConfiguration('gyro_fall_rads'),
                'confirm_time': LaunchConfiguration('confirm_time'),
                'recover_time': LaunchConfiguration('recover_time'),
                'enabled': LaunchConfiguration('enabled'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),

        Node(
            package='yantra_safety',
            executable='recovery_manager',
            name='recovery_manager',
            output='screen',
            parameters=[{
                'auto_getup': ParameterValue(LaunchConfiguration('auto_getup'), value_type=bool),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])