
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare



def generate_launch_description():

    robot_name = ""            # noqa: F841  keep for configure.py's regex; run in global namespace
    walk_package = "quintic_walk"

    # Mode launch argument
    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['sprint', 'marathon'],
        description='Execution mode: sprint or marathon'
    )
    mode = LaunchConfiguration('mode')

    stm32_port_arg = DeclareLaunchArgument('stm32_port', default_value='/dev/stm32')
    stm32_baudrate_arg = DeclareLaunchArgument('stm32_baudrate', default_value='115200')
    use_heading_arg = DeclareLaunchArgument(
        'use_heading', default_value='true',
        description='Start yantra_heading (heading hold + turns). Teleop/mission then publish /cmd_vel_raw')
    use_safety_arg = DeclareLaunchArgument(
        'use_safety', default_value='true',
        description='Start yantra_safety fall_detector + recovery_manager')
    use_odometry_fuser_arg = DeclareLaunchArgument(
        'use_odometry_fuser', default_value='true',
        description='Start robot_localization EKF and distance_tracker')
    use_mission_arg = DeclareLaunchArgument(
        'use_mission', default_value='false',
        description='Start yantra_mission sequencer (off by default)')
    auto_getup_arg = DeclareLaunchArgument(
        'auto_getup',
        default_value=PythonExpression(["'false' if '", mode, "' == 'sprint' else 'true'"]),
        description='Enable automatic get-up recovery (off in sprint, on in marathon)')

    ros2_controller_param = PathJoinSubstitution(
        [
            FindPackageShare('command_center'),
            'config',
            'controller.yaml',
        ]
    )

    microcontroller_hardware_node = Node(
            package='microcontroller_hardware_node',
            executable='microcontroller_hardware_node',
            name='microcontroller_hardware_node',
            parameters=[{
                'port': LaunchConfiguration('stm32_port'),
                'baudrate': ParameterValue(LaunchConfiguration('stm32_baudrate'), value_type=int),
            }],
        )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controller_param],
        output="both",
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
    )
    
    # First launch file - move_group
    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('yantra_moveit_config'),
                'launch',
                'move_group.launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'publish_robot_state': 'true',
        }.items()
    )
    
    # Second launch file - quintic_walk controller (delayed)
    quintic_walk_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('quintic_walk'),
                'launch',
                'controller.launch.py'
            ])
        ),
        launch_arguments={'mode': mode, 'use_sim_time': 'false'}.items()
    )
    param_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('param_manager'),
                'launch',
                'param_manager.launch.py'
            ])
        ),
        launch_arguments={
            'walk_package': walk_package,
            'mode': mode,
        }.items()
    ) 

    head_controller_launch = IncludeLaunchDescription(  # noqa: F841  optional, disabled below
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('head_controller'),
                'launch',
                'yantra.launch.py'
            ])
        )
    )

    # Heading hold / turns: between /cmd_vel_raw (teleop, mission) and /cmd_vel (quintic_walk)
    heading_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('yantra_heading'), 'launch', 'heading.launch.py'])
        ),
        launch_arguments={'use_sim_time': 'false', 'mode': mode}.items(),
        condition=IfCondition(LaunchConfiguration('use_heading'))
    )

    # Delay the controller launch to give move_group time to start
    delayed_quintic_walk_launch = TimerAction(
        period=10.0,  # Wait 10 seconds before launching controller
        actions=[quintic_walk_launch, heading_launch]
    )

    # Real-robot safety (fall_detector + recovery_manager), odometry fusion, and mission
    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('yantra_safety'), 'launch', 'fall_detector.launch.py'])
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'mode': mode,
            'auto_getup': LaunchConfiguration('auto_getup'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_safety')),
    )
    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('yantra_odometry_fuser'), 'launch', 'ekf.launch.py'])
        ),
        launch_arguments={'use_sim_time': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )
    distance_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('yantra_odometry_fuser'), 'launch', 'distance_tracker.launch.py'])
        ),
        launch_arguments={'use_sim_time': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )
    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('yantra_mission'), 'launch', 'mission_node.launch.py'])
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'mode': mode,
            'use_heading': LaunchConfiguration('use_heading'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_mission')),
    )
    
    
    has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))

    # Only defined with a display; on a headless robot it was used anyway -> NameError at launch
    optional_actions = []
    if has_display:
        auxiliary_node = ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-c',
                 'source install/setup.bash && '
                 'ros2 launch rosbridge_server rosbridge_websocket_launch.xml; exec bash'],
            output='screen'
        )
        optional_actions.append(auxiliary_node)

    return LaunchDescription([
        mode_arg,
        LogInfo(msg=['MODE: ', mode]),
        GroupAction([
            # PushRosNamespace(robot_name),   # removed: run in the global namespace
            stm32_port_arg,
            stm32_baudrate_arg,
            use_heading_arg,
            use_safety_arg,
            use_odometry_fuser_arg,
            use_mission_arg,
            auto_getup_arg,
            *optional_actions,
            param_manager_launch,
            microcontroller_hardware_node,
            move_group_launch,
            control_node,
            delayed_quintic_walk_launch,
            safety_launch,
            ekf_launch,
            distance_launch,
            mission_launch,
            # head_controller_launch,
        ])
    ])