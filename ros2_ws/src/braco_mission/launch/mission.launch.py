# Copyright 2026 SEA:ME Team 2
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

"""
The planning side of the real arm, in one launch: MoveIt 2 and the mission node.

Starts braco_moveit_config's real.launch.py without RViz (the domain check, then move_group) and
move_to_pose.launch.py with real:=true (the real arm's model, use_control, the real gripper).
The arm side (arm_driver, ros2_control, arm_controller) runs on another machine and is reached
over DDS. move_to_pose waits for move_group by itself, so both start together.

  ros2 launch braco_mission mission.launch.py
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, launch_file, arguments):
    """Include `launch_file` of `package` with `arguments` (a dict of strings)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        include('braco_moveit_config', 'real.launch.py', {'rviz': 'false'}),
        include('braco_mission', 'move_to_pose.launch.py', {'real': 'true'}),
    ])
