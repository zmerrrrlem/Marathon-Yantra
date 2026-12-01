"""Launch file for the fall detector node."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='/imu_sensor_broadcaster/imu',
        description='IMU topic to subscribe to'
    )

    tilt_warn_arg = DeclareLaunchArgument(
        'tilt_warn_deg',
        default_value='30.0',
        description='Tilt warning threshold in degrees (UPRIGHT/FALLING boundary)'
    )

    tilt_fall_arg = DeclareLaunchArgument(
        'tilt_fall_deg',
        default_value='45.0',
        description='Fall detection threshold in degrees'
    )

    tilt_fallen_arg = DeclareLaunchArgument(
        'tilt_fallen_deg',
        default_value='70.0',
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

    # Mode-specific tilt warning defaults
    # marathon: 30.0, sprint: 35.0
    mode_default_tilt_warn = {
        'marathon': '30.0',
        'sprint': '35.0'
    }

    return LaunchDescription([
        imu_topic_arg,
        tilt_warn_arg,
        tilt_fall_arg,
        tilt_fallen_arg,
        gyro_fall_arg,
        confirm_time_arg,
        recover_time_arg,
        enabled_arg,
        use_sim_time_arg,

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
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
        ),
    ])