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
The launch description of launch/mission.launch.py, built without starting anything.

At start it must only wait for the arm (one /joint_states message from the Jetson). When the wait
ends it includes braco_moveit_config's real.launch.py without RViz and this package's
move_to_pose.launch.py on the real arm, and starts link_heartbeat, respawned; nothing else. If
the wait is stopped, the launch shuts down. When move_to_pose exits, the launch shuts down too;
when link_heartbeat exits, it does not. The exit handlers are driven with a ProcessExited event.
"""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.events.process import ProcessExited
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'mission.launch.py'


def resolve(context, value):
    """Return a string, a substitution or a list of them as text."""
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


@pytest.fixture(scope='module')
def entities():
    spec = importlib.util.spec_from_file_location('mission_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description().entities


def of_type(found, cls):
    return [e for e in found if isinstance(e, cls)]


def exited(action, returncode):
    return ProcessExited(action=action, name='process', cmd=[], cwd=None, env=None, pid=1,
                         returncode=returncode)


def process(command):
    """Stand in for a process started inside an include, as the handler sees it."""
    return SimpleNamespace(process_description=SimpleNamespace(final_cmd=command))


def wait_and_handlers(entities):
    """Return the wait process, the handler of its exit and the handler of move_to_pose's."""
    (wait,) = of_type(entities, ExecuteProcess)
    on_wait, on_mission = [r.event_handler for r in of_type(entities, RegisterEventHandler)]
    return wait, on_wait, on_mission


def includes(found):
    """Return [(launch file path, {argument: value})] of every include, in order."""
    context = LaunchContext()
    result = []
    for entity in found:
        assert isinstance(entity, IncludeLaunchDescription)
        # The location is only resolved (to the installed file) when the description is loaded
        source = entity.launch_description_source
        assert source.get_launch_description(context).entities
        arguments = {resolve(context, k): resolve(context, v) for k, v in entity.launch_arguments}
        result.append((source.location, arguments))
    return result


def test_only_the_wait_for_the_arm_at_start(entities):
    """Nothing of MoveIt at start: one process that waits for /joint_states, with no limit."""
    assert of_type(entities, IncludeLaunchDescription) == []
    wait, on_wait, _ = wait_and_handlers(entities)
    command = ' '.join(resolve(LaunchContext(), part) for part in wait.cmd)
    assert command.startswith('bash -c until ')
    assert 'ros2 topic echo --once /joint_states sensor_msgs/msg/JointState' in command
    assert on_wait.matches(exited(wait, 0))


def test_arm_up_starts_moveit_without_rviz_then_the_mission_on_the_real_arm(entities):
    wait, on_wait, _ = wait_and_handlers(entities)
    started = on_wait.handle(exited(wait, 0), LaunchContext())
    (moveit, moveit_args), (mission, mission_args) = includes(
        of_type(started, IncludeLaunchDescription))
    assert moveit.endswith('braco_moveit_config/launch/real.launch.py')
    assert moveit_args == {'rviz': 'false'}
    assert mission.endswith('braco_mission/launch/move_to_pose.launch.py')
    assert mission_args == {'real': 'true'}
    # The includes and the heartbeat node, nothing else
    assert len(started) == 3


def test_arm_up_starts_the_heartbeat_respawned(entities):
    """link_heartbeat starts with MoveIt and comes back when it exits (no cable at its start)."""
    wait, on_wait, _ = wait_and_handlers(entities)
    (heartbeat,) = of_type(on_wait.handle(exited(wait, 0), LaunchContext()), Node)
    assert (heartbeat.node_package, heartbeat.node_executable) == (
        'braco_mission', 'link_heartbeat')
    # launch keeps them as private attributes of ExecuteLocal, with no public getter
    assert heartbeat._ExecuteLocal__respawn is True
    assert heartbeat._ExecuteLocal__respawn_delay == 2.0


@pytest.mark.parametrize('returncode', [1, -2, -15])
def test_wait_stopped_shuts_down(entities, returncode):
    """The wait ended without the arm (the container stopped): no MoveIt, the launch shuts down."""
    wait, on_wait, _ = wait_and_handlers(entities)
    (shutdown,) = on_wait.handle(exited(wait, returncode), LaunchContext())
    assert isinstance(shutdown, Shutdown)


@pytest.mark.parametrize('returncode', [0, 1, -9])
def test_move_to_pose_exit_shuts_down(entities, returncode):
    """move_to_pose exits, for any reason: the launch shuts down (the mission container stops)."""
    _, _, on_mission = wait_and_handlers(entities)
    move_to_pose = process(['/ws/install/braco_mission/lib/braco_mission/move_to_pose',
                            '--ros-args'])
    assert on_mission.matches(exited(move_to_pose, returncode))
    assert not on_mission.matches(exited(process(['/opt/ros/lib/move_group', '--ros-args']), 0))
    assert not on_mission.matches(exited(process(['bash', '-c', 'move_to_pose']), 0))
    # The heartbeat respawns instead: its exit must not end the launch
    assert not on_mission.matches(exited(process(
        ['/ws/install/braco_mission/lib/braco_mission/link_heartbeat', '--ros-args']), 1))
    (shutdown,) = on_mission.handle(exited(move_to_pose, returncode), LaunchContext())
    assert isinstance(shutdown, Shutdown)
