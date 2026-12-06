import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context).lower()
    video_device = LaunchConfiguration('video_device').perform(context)
    with_motion = LaunchConfiguration('with_motion').perform(context).lower() == 'true'
    use_safety = LaunchConfiguration('use_safety').perform(context)
    use_mission = LaunchConfiguration('use_mission').perform(context)
    model_path = LaunchConfiguration('model_path').perform(context)

    deeplearning_dir = get_package_share_directory('yantra_vision_deeplearning')

    if not model_path:
        model_path = os.path.join(deeplearning_dir, 'models', 'FL3_openvino_int8')

    actions = [
        LogInfo(msg=f"=== Launching Yantra Competition: [{mode.upper()}] ===")
    ]
    if mode in ['penalty_kick', 'penalty', 'united_soccer', 'soccer'] and not os.path.exists(model_path):
        actions.append(LogInfo(
            msg=f"[WARN] Vision model_path not found at '{model_path}'. Pass model_path:=... if using OpenVINO inference."
        ))

    # Select vision launch based on mode (delegated to yantra_vision_deeplearning)
    if mode in ['penalty_kick', 'penalty']:
        vision_launch = os.path.join(deeplearning_dir, 'launch', 'penalty_kick_vision.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(vision_launch),
                launch_arguments={
                    'video_device': video_device,
                    'model_path': model_path,
                }.items()
            )
        )
    elif mode in ['united_soccer', 'soccer']:
        vision_launch = os.path.join(deeplearning_dir, 'launch', 'united_soccer_vision.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(vision_launch),
                launch_arguments={
                    'video_device': video_device,
                    'model_path': model_path,
                }.items()
            )
        )
    else:
        # Generic / Sprint / Other
        actions.append(
            Node(
                package='usb_cam',
                executable='usb_cam_node_exe',
                name='camera',
                output='screen',
                parameters=[{
                    'video_device': video_device,
                    'image_width': 640,
                    'image_height': 480,
                    'framerate': 30.0,
                    'pixel_format': 'yuyv',
                    'io_method': 'mmap',
                    'camera_name': 'usb_cam',
                    'frame_id': 'camera_link',
                }],
                remappings=[('image_raw', '/camera/image_raw')]
            )
        )

    # Optional motion stack
    if with_motion:
        walking_mode = 'sprint' if mode == 'sprint' else 'marathon'
        actions.append(LogInfo(msg="Bringing up Yantra motion controllers..."))
        cmd_center_dir = get_package_share_directory('command_center')
        motion_launch = os.path.join(cmd_center_dir, 'launch', 'execute_motion.launch.py')
        if os.path.exists(motion_launch):
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(motion_launch),
                    launch_arguments={
                        'mode': walking_mode,
                        'use_safety': use_safety,
                        'use_mission': use_mission,
                    }.items(),
                )
            )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='penalty_kick',
            description='Competition mode: [penalty_kick | united_soccer | sprint | obstacle_challenge]'
        ),
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video2',
            description='Camera device path (default: /dev/video2 for Microsoft LifeCam)'
        ),
        DeclareLaunchArgument(
            'with_motion',
            default_value='false',
            description='Whether to also launch motion controllers (execute_motion)'
        ),
        DeclareLaunchArgument(
            'use_safety',
            default_value='true',
            description='Enable fall_detector and recovery_manager when with_motion:=true'
        ),
        DeclareLaunchArgument(
            'use_mission',
            default_value='false',
            description='Enable autonomous mission_node when with_motion:=true'
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='',
            description='Override path to OpenVINO vision model directory'
        ),
        OpaqueFunction(function=launch_setup)
    ])
