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

It must include braco_moveit_config's real.launch.py without RViz and this package's
move_to_pose.launch.py on the real arm, and nothing else.
"""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'mission.launch.py'


def resolve(context, value):
    """Return a string, a substitution or a list of them as text."""
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def includes():
    """Return [(launch file path, {argument: value})] of every include, in order."""
    spec = importlib.util.spec_from_file_location('mission_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    found = []
    for entity in module.generate_launch_description().entities:
        assert isinstance(entity, IncludeLaunchDescription)
        # The location is only resolved (to the installed file) when the description is loaded
        source = entity.launch_description_source
        assert source.get_launch_description(context).entities
        arguments = {resolve(context, k): resolve(context, v) for k, v in entity.launch_arguments}
        found.append((source.location, arguments))
    return found


def test_moveit_without_rviz_then_the_mission_on_the_real_arm():
    (moveit, moveit_args), (mission, mission_args) = includes()
    assert moveit.endswith('braco_moveit_config/launch/real.launch.py')
    assert moveit_args == {'rviz': 'false'}
    assert mission.endswith('braco_mission/launch/move_to_pose.launch.py')
    assert mission_args == {'real': 'true'}
