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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_ros.descriptions


def generate_launch_description():

    # Launch Arguments
    mode = LaunchConfiguration('mode')
    mode_arg = DeclareLaunchArgument(
        'mode', default_value='marathon',
        choices=['sprint', 'marathon'],
        description='Walking mode: sprint or marathon'
    )
    # On the real robot there is no imu_sensor ros2_control interface (the
    # Microcontroller block in yantra.ros2_control.xacro is disabled).
    # microcontroller_hardware_node publishes /imu_sensor_broadcaster/imu instead,
    # so spawning the broadcaster only produces a failed-activation error.
    use_imu_broadcaster_arg = DeclareLaunchArgument(
        'use_imu_broadcaster', default_value='false',
        description='Spawn imu_sensor_broadcaster (enable only when an imu_sensor '
                    'hardware interface exists)'
    )
    quintic_walk_params = PathJoinSubstitution(
        [FindPackageShare('quintic_walk'), 'config', 'modes', mode, 'walking.yaml']
    )
    
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )
    quintic_walk_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["quintic_walk", "--param-file", quintic_walk_params],
    )

    imu_sensor_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster"],
        condition=IfCondition(LaunchConfiguration('use_imu_broadcaster')),
    )

    return LaunchDescription([
        mode_arg,
        use_imu_broadcaster_arg,
        joint_state_broadcaster_spawner,
        quintic_walk_spawner,
        imu_sensor_broadcaster_spawner
    ])
