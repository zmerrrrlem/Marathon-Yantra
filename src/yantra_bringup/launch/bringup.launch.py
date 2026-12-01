# Copyright 2022 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bringup for the (non-Gazebo) robot control stack.

This launches ros2_control, the broadcasters, MoveIt, heading control and the
optional safety / odometry / mission / reset utilities. For the Gazebo
simulation use `ros2 launch quintic_walk yantra_gazebo.launch.py` instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    move_group_launch = ExecuteProcess(
        cmd=['ros2', 'launch', 'yantra_moveit_config', 'move_group.launch.py'],
        output='screen'
    )

    # Launch Arguments
    controller_param = PathJoinSubstitution(
        [
            FindPackageShare('yantra_bringup'),
            'config',
            'controller.yaml',
        ]
    )

    use_odometry_fuser_arg = DeclareLaunchArgument(
        'use_odometry_fuser', default_value='true',
        description='Launch odometry fuser (EKF + distance tracker)'
    )

    use_heading_arg = DeclareLaunchArgument(
        'use_heading', default_value='true',
        description='Launch yantra_heading heading_controller'
    )

    use_safety_arg = DeclareLaunchArgument(
        'use_safety', default_value='true',
        description='Launch yantra_safety fall_detector'
    )

    use_reset_service_arg = DeclareLaunchArgument(
        'use_reset_service', default_value='true',
        description='Launch the /reset_pose service'
    )

    use_mission_arg = DeclareLaunchArgument(
        'use_mission', default_value='false',
        description='Launch the mission sequencer (does not auto-start)'
    )

    mode = LaunchConfiguration('mode')
    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['sprint', 'marathon'],
        description='Walking/mission mode: sprint or marathon'
    )
    mission_file_arg = DeclareLaunchArgument(
        'mission_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('yantra_mission'), 'config', 'modes',
            ['mission_', mode, '.yaml'],
        ]),
        description='Mission YAML used when use_mission:=true'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Pass use_sim_time to heading/safety/odometry/mission nodes. This launch is '
                    'for the real robot (no /clock), so it must default to false: with true, the '
                    'nodes wait for a sim clock that never comes and never publish'
    )

    # Heading launch (conditioned on use_heading arg)
    heading_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_heading'), 'launch', 'heading.launch.py')
        ),
        launch_arguments={
            'config': os.path.join(get_package_share_directory('yantra_heading'), 'config', 'heading.yaml'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_heading')),
    )

    # Fall detection (publishes /robot_state)
    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_safety'), 'launch', 'fall_detector.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_safety')),
    )

    # Odometry fusion (robot_localization EKF -> /odometry/filtered)
    odometry_fuser_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_odometry_fuser'), 'launch', 'ekf.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )

    distance_tracker_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_odometry_fuser'), 'launch', 'distance_tracker.launch.py')
        ),
        launch_arguments={
            'target_distance': '400.0',
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_odometry_fuser')),
    )

    reset_service_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_control'), 'launch', 'reset_service.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_reset_service')),
    )

    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('yantra_mission'), 'launch', 'mission_node.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'use_heading': LaunchConfiguration('use_heading'),
            'mission_file': LaunchConfiguration('mission_file'),
            'mode': LaunchConfiguration('mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_mission')),
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controller_param],
        output="both",
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    imu_sensor_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster"],
    )

    return LaunchDescription([
        use_odometry_fuser_arg,
        use_heading_arg,
        use_safety_arg,
        use_reset_service_arg,
        use_mission_arg,
        mode_arg,
        mission_file_arg,
        use_sim_time_arg,
        control_node,
        joint_state_broadcaster_spawner,
        imu_sensor_broadcaster_spawner,
        heading_launch,
        safety_launch,
        odometry_fuser_launch,
        distance_tracker_launch,
        reset_service_launch,
        mission_launch,
        move_group_launch,
    ])
