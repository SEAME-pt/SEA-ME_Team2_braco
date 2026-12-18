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

The arm side (arm_driver, ros2_control, arm_controller) runs on another machine and is reached
over DDS. First the launch waits for it, with no time limit: one /joint_states message, a log
line every 10 s until then. So the Pi may start before the Jetson (boot, make up), and the
domain check still runs with the arm up.

Then it starts braco_moveit_config's real.launch.py without RViz (the domain check, then
move_group) and move_to_pose.launch.py with real:=true (the real arm's model, use_control, the
real gripper). move_to_pose waits for move_group by itself, so both start together. When
move_group or move_to_pose exits, the launch shuts down and the mission container stops.

With them starts link_heartbeat: arm/heartbeat at 20 Hz, without which arm_driver latches a STOP
as soon as the page or a mission moves the arm. After the wait the cable to the Jetson works, so
it starts; if it exits anyway (started without the cable, its DDS participant cannot be created),
it is started again every 2 s instead of shutting the launch down.

  ros2 launch braco_mission mission.launch.py
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import (ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler,
                            Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# With the type given, echo waits for a publisher instead of failing at once
WAIT_FOR_ARM = (
    'until timeout 10 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState '
    '>/dev/null 2>&1; do echo "waiting for the arm (/joint_states): is the Jetson up?"; done; '
    'echo "the arm is up: starting MoveIt and the mission"')


def include(package, launch_file, arguments):
    """Include `launch_file` of `package` with `arguments` (a dict of strings)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=arguments.items())


def is_move_to_pose(action):
    # The node lives in the included launch: match it by its executable
    return Path(action.process_description.final_cmd[0]).name == 'move_to_pose'


def generate_launch_description():
    wait = ExecuteProcess(cmd=['bash', '-c', WAIT_FOR_ARM], output='screen')

    def on_wait_exit(event, context):
        # Only a stop (docker stop, Ctrl-C) ends the wait without the arm
        if event.returncode != 0:
            return [Shutdown(reason='stopped while waiting for the arm')]
        return [include('braco_moveit_config', 'real.launch.py', {'rviz': 'false'}),
                include('braco_mission', 'move_to_pose.launch.py', {'real': 'true'}),
                Node(package='braco_mission', executable='link_heartbeat', output='screen',
                     respawn=True, respawn_delay=2.0)]

    return LaunchDescription([
        wait,
        RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=on_wait_exit)),
        # Without the mission node the page's goals go nowhere: end the launch instead of idling
        RegisterEventHandler(OnProcessExit(target_action=is_move_to_pose,
                                           on_exit=[Shutdown(reason='move_to_pose exited')])),
    ])
