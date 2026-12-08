import os
import shutil
import subprocess
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    OpaqueFunction,
    TimerAction,
    DeclareLaunchArgument,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.conditions import IfCondition
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from xacro import process_file

def resolve_world(world):
    """Map the `world` launch argument to (gz world arg, world name).

    `empty` keeps Gazebo's built-in empty world. A bare name such as
    `fira_sprint` loads yantra_description/worlds/<name>.sdf. A path to an
    .sdf file is used as is. The world name inside our SDFs equals the stem.
    """
    if world in ('', 'empty', 'empty.sdf'):
        return 'empty.sdf', 'empty'
    if world.endswith('.sdf') and os.path.isfile(world):
        return world, os.path.splitext(os.path.basename(world))[0]
    path = os.path.join(get_package_share_directory('yantra_description'), 'worlds', world + '.sdf')
    if not os.path.isfile(path):
        raise RuntimeError(f"[yantra_gazebo] world '{world}' not found at {path}")
    return path, world


def launch_gazebo(context, *args, **kwargs):
    """Start Gazebo with the selected world (server only on headless machines)."""
    world_arg, _ = resolve_world(LaunchConfiguration('world').perform(context))
    display_available = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    gz_args = f"-v 1 -r {world_arg}" if display_available else f"-v 1 -s -r {world_arg}"
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true'
        }.items()
    )]


def launch_gazebo_control_in_terminal(context, *args, **kwargs):
    """Launch gazebo.control.py in a new terminal, only when a display exists."""
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        print("[yantra_gazebo] No display detected; skipping gazebo.control.py terminal.")
        return
    if shutil.which("gnome-terminal") is None:
        print("[yantra_gazebo] gnome-terminal not found; skipping gazebo.control.py terminal.")
        return
    control_script_path = os.path.join(
        get_package_share_directory('yantra_description'), 'launch', 'gazebo.control.py'
    )
    _, world_name = resolve_world(LaunchConfiguration('world').perform(context))
    subprocess.Popen([
        "gnome-terminal", "--", "python3", control_script_path, world_name
    ])

def launch_dummy_vision(context, *args, **kwargs):
    """Optionally launch dummy_arena_vision (and arena_navigator) for the selected world."""
    use_dummy_vision = LaunchConfiguration('use_dummy_vision').perform(context).lower() == 'true'
    use_arena_nav = LaunchConfiguration('use_arena_nav').perform(context).lower() == 'true'
    use_mission = LaunchConfiguration('use_mission').perform(context).lower() == 'true'

    if use_mission and use_arena_nav:
        raise RuntimeError(
            '[yantra_gazebo] use_mission:=true and use_arena_nav:=true cannot both be enabled '
            '(both write /cmd_vel_raw and /heading/turn_deg).'
        )

    if not use_dummy_vision:
        return []

    world_arg, world_name = resolve_world(LaunchConfiguration('world').perform(context))
    world_sdf = world_arg if os.path.isfile(world_arg) else ''
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_arena_vision'),
            'launch',
            'dummy_marathon.launch.py',
        )),
        launch_arguments={
            'use_sim_time': 'true',
            'world': world_name,
            'world_sdf': world_sdf,
            'with_navigator': 'true' if use_arena_nav else 'false',
            'with_head_tracker': LaunchConfiguration('use_head_tracker'),
            'auto_start': LaunchConfiguration('arena_nav_auto_start'),
        }.items(),
    )]


def generate_launch_description():
    # ======================== ENVIRONMENT SETUP ========================
    # Gazebo resolves package:// mesh URIs as model://<package>/..., so the
    # parent of the installed package share directory must be on the path.
    yantra_description = get_package_share_directory('yantra_description')
    gazebo_resource_path = os.pathsep.join(filter(None, [
        os.path.dirname(yantra_description),
        os.path.join(yantra_description, 'urdf'),
        # FIRA arena marker models (model://fira_marker_*, model://fira_apriltag_*)
        os.path.join(yantra_description, 'worlds', 'models'),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]))

    env_vars = [
        # Required for Gazebo-ROS 2 communication
        SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=[FindPackageShare('ros_gz_sim'), '/lib']
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=gazebo_resource_path
        ),
    ]

    # ======================== ROBOT DESCRIPTION ========================
    # Declare launch argument for robot namespace
    robot_namespace_arg = DeclareLaunchArgument(
        "robot",
        default_value="",
        description='Namespace for the robot'
    )

    # Declare launch argument for heading control
    use_heading_arg = DeclareLaunchArgument(
        "use_heading", default_value="true",
        description='Launch yantra_heading heading_controller with the sim'
    )

    # Optional stack launched alongside the sim
    use_safety_arg = DeclareLaunchArgument(
        "use_safety", default_value="true",
        description='Launch yantra_safety fall_detector'
    )
    use_odometry_fuser_arg = DeclareLaunchArgument(
        "use_odometry_fuser", default_value="true",
        description='Launch robot_localization EKF and distance tracker'
    )
    use_reset_service_arg = DeclareLaunchArgument(
        "use_reset_service", default_value="true",
        description='Launch the /reset_pose service'
    )
    use_mission_arg = DeclareLaunchArgument(
        "use_mission", default_value="false",
        description='Launch the mission sequencer (does not auto-start)'
    )
    use_dummy_vision_arg = DeclareLaunchArgument(
        "use_dummy_vision", default_value="false",
        description='Launch yantra_arena_vision dummy_arena_vision node'
    )
    use_arena_nav_arg = DeclareLaunchArgument(
        "use_arena_nav", default_value="false",
        description='Launch yantra_arena_vision arena_navigator node'
    )
    arena_nav_auto_start_arg = DeclareLaunchArgument(
        "arena_nav_auto_start", default_value="false",
        description='Auto-start arena_navigator immediately on launch'
    )
    use_head_controller_arg = DeclareLaunchArgument(
        "use_head_controller", default_value="true",
        description='Spawn head_position_controller for head_pan and head_tilt'
    )
    use_head_tracker_arg = DeclareLaunchArgument(
        "use_head_tracker", default_value="true",
        description='Launch head_tracker when use_dummy_vision:=true'
    )
    spawn_x_arg = DeclareLaunchArgument(
        "spawn_x", default_value="0.0",
        description='Robot spawn X coordinate in Gazebo world'
    )
    spawn_y_arg = DeclareLaunchArgument(
        "spawn_y", default_value="0.0",
        description='Robot spawn Y coordinate in Gazebo world'
    )
    spawn_yaw_arg = DeclareLaunchArgument(
        "spawn_yaw", default_value="0.0",
        description='Robot spawn yaw (rad) in Gazebo world'
    )
    mode = LaunchConfiguration('mode')
    mode_arg = DeclareLaunchArgument(
        "mode", default_value="marathon",
        choices=["sprint", "marathon"],
        description='Walking/mission mode: sprint or marathon'
    )
    mission_file_arg = DeclareLaunchArgument(
        "mission_file",
        default_value=PathJoinSubstitution([
            FindPackageShare('yantra_mission'), 'config', 'modes',
            ['mission_', mode, '.yaml'],
        ]),
        description='Mission YAML used when use_mission:=true'
    )

    # Get the value of the robot namespace
    namespace = LaunchConfiguration("robot")
    robot_xacro_path = os.path.join(yantra_description, 'urdf', 'yantra_compose.urdf.xacro')
    robot_description = process_file(robot_xacro_path, mappings={'sim_mode': 'true'}).toxml()

    # Mode configuration
    gazebo_walking_params = PathJoinSubstitution(
        [FindPackageShare('quintic_walk'), 'config', 'gazebo_sim', 'modes', mode, 'walking.yaml']
    )

    # ======================== GAZEBO SETUP ========================
    world_arg = DeclareLaunchArgument(
        "world", default_value="empty",
        description="empty | fira_sprint | fira_marathon | path/to/world.sdf"
    )
    gazebo_launch = OpaqueFunction(function=launch_gazebo)

    # Head camera -> ROS. Same topics as the real usb_cam (competition.launch.py),
    # so vision nodes run unchanged in sim.
    use_camera_bridge_arg = DeclareLaunchArgument(
        "use_camera_bridge", default_value="true",
        description='Bridge the Gazebo head camera to /camera/image_raw'
    )
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        arguments=[
            '/gazebo/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/gazebo/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            ('/gazebo/camera/image_raw', '/camera/image_raw'),
            ('/gazebo/camera/camera_info', '/camera/camera_info'),
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_camera_bridge')),
    )

    # ======================== TIME SYNCHRONIZATION ========================
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # ======================== ROBOT SPAWNING ========================
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        arguments=[
            '-topic', [namespace, '/robot_description'],
            '-name', 'yantra',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.275',
            '-Y', LaunchConfiguration('spawn_yaw'),
            '-allow_renaming', 'true',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ======================== CONTROLLERS ========================
    controller_params = PathJoinSubstitution(
        [FindPackageShare('quintic_walk'), 'config', 'gazebo_sim', 'controller.yaml']
    )

    quintic_walk_params = gazebo_walking_params

    # ======================== MOVEIT (SRDF ONLY) ========================
    # quintic_walk needs the SRDF (/robot_description_semantic) and the
    # robot_description_kinematics parameters, which it copies from the
    # move_group parameter server in on_configure.  Do NOT let move_group
    # publish /robot_description: gz_ros2_control would parse it and try to
    # load the real DynamixelHardware plugin, which fails in simulation and
    # takes the controller manager down with it.
    moveit_config = (
        MoveItConfigsBuilder("yantra", package_name="yantra_moveit_config")
        .robot_description_semantic(file_path="config/yantra.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .robot_description(file_path=robot_xacro_path, mappings={"sim_mode": "true"})
        .planning_scene_monitor(
            publish_robot_description=False,
            publish_robot_description_semantic=True,
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    moveit_config.move_group_capabilities = {
        "capabilities": "move_group/MoveGroupKinematicsService"
    }

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
    )

    robot_state_publisher = Node(
        namespace=namespace,
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
    )

    joint_state_broadcaster = Node(
        namespace=namespace,
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    imu_broadcaster = Node(
        namespace=namespace,
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster'],
        output='screen'
    )

    quintic_walk_controller = Node(
        namespace=namespace,
        package='controller_manager',
        executable='spawner',
        arguments=['quintic_walk', '--param-file', quintic_walk_params],
        output='screen'
    )

    head_position_controller = Node(
        namespace=namespace,
        package='controller_manager',
        executable='spawner',
        arguments=['head_position_controller', '--param-file', controller_params],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_head_controller')),
    )

    # Gazebo hosts the controller manager via the gz_ros2_control URDF plugin.
    # Give it time to come up before asking spawners to attach to it.  Spawn
    # the controllers strictly one after another: the spawner processes exit
    # as soon as their controller is active, so each OnProcessExit starts the
    # next one.  Running them in parallel let quintic_walk configure before
    # joint_states/imu existed and produce "invalid state" noise.
    delayed_controller_manager = TimerAction(
        period=10.0,
        actions=[joint_state_broadcaster],
    )
    spawn_imu_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[imu_broadcaster],
        )
    )
    spawn_walk_after_imu = RegisterEventHandler(
        OnProcessExit(
            target_action=imu_broadcaster,
            on_exit=[quintic_walk_controller],
        )
    )
    spawn_head_after_walk = RegisterEventHandler(
        OnProcessExit(
            target_action=quintic_walk_controller,
            on_exit=[head_position_controller],
        )
    )

    # Launch heading controller (default: true)
    heading_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_heading'), 'launch', 'heading.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_heading')),
    )

    # Fall detection (publishes /robot_state)
    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_safety'), 'launch', 'fall_detector.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_safety')),
    )

    # Odometry fusion (robot_localization EKF -> /odometry/filtered)
    odometry_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_odometry_fuser'), 'launch', 'ekf.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )

    # Cumulative distance (/walk_distance_m, /walk_distance_reset)
    distance_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_odometry_fuser'), 'launch', 'distance_tracker.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )

    # /reset_pose service
    reset_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_control'), 'launch', 'reset_service.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('use_reset_service')),
    )

    # Mission sequencer (off by default; start it explicitly)
    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_mission'), 'launch', 'mission_node.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'use_heading': LaunchConfiguration('use_heading'),
            'mission_file': LaunchConfiguration('mission_file'),
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_mission')),
    )

    return LaunchDescription([
        robot_namespace_arg,
        use_heading_arg,
        use_safety_arg,
        use_odometry_fuser_arg,
        use_reset_service_arg,
        use_mission_arg,
        use_dummy_vision_arg,
        use_arena_nav_arg,
        arena_nav_auto_start_arg,
        use_head_controller_arg,
        use_head_tracker_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_yaw_arg,
        mode_arg,
        mission_file_arg,
        world_arg,
        use_camera_bridge_arg,
        *env_vars,

        # Core simulation
        gazebo_launch,
        clock_bridge,
        camera_bridge,

        # Robot
        robot_state_publisher,
        spawn_robot,
        move_group,

        # Control stack (delayed until Gazebo's controller manager is ready,
        # then chained JSB -> IMU -> quintic_walk)
        delayed_controller_manager,
        spawn_imu_after_jsb,
        spawn_walk_after_imu,
        spawn_head_after_walk,

        # Heading control
        heading_launch,

        # Safety, odometry and utilities
        safety_launch,
        odometry_launch,
        distance_launch,
        reset_launch,
        mission_launch,
        OpaqueFunction(function=launch_dummy_vision),

        # Launch gazebo.control.py in a new terminal when a display is available
        OpaqueFunction(function=launch_gazebo_control_in_terminal),
    ])