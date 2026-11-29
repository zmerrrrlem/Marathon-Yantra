import launch
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
import launch_ros.substitutions
import os


def generate_launch_description():
    controller_params = os.path.join(
        get_package_share_directory('yantra_teleop'), 'config/gamepad_config.yaml'
    )
    
    use_heading_arg = DeclareLaunchArgument(
        'use_heading', default_value='true',
        description='Remap cmd_vel to cmd_vel_raw when heading enabled'
    )
    
    joy_node = launch_ros.actions.Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{'deadzone': 0.1, 'autorepeat_rate': 10.0}]
    )

    # use_heading:=true  -> publish /cmd_vel_raw (yantra_heading forwards it to /cmd_vel)
    # use_heading:=false -> publish /cmd_vel directly
    # Must be evaluated at launch time: a plain Python `if LaunchConfiguration(...)` is
    # always True (it tests the object, not the value), so the remap was always applied.
    cmd_vel_topic = PythonExpression([
        "'/cmd_vel_raw' if '", LaunchConfiguration('use_heading'),
        "'.lower() in ('true', '1', 'yes') else '/cmd_vel'"])
    teleop_remappings = [('cmd_vel', cmd_vel_topic)]

    joy_to_twist_node = launch_ros.actions.Node(
        package='yantra_teleop',
        executable='yantra_teleop',
        name='yantra_teleop',
        parameters=[
            {'type': LaunchConfiguration('type')},
            controller_params
        ],
        remappings=teleop_remappings
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'type', default_value='custom', description='Sets the controller type e.g. custom, xbox'
        ),
        use_heading_arg,
        joy_node,
        joy_to_twist_node
    ])
