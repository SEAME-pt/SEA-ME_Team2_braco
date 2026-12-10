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

"""rviz/camera.rviz: the settings that fail silently when wrong."""

from pathlib import Path

import pytest
import yaml

_CONFIG = Path(__file__).resolve().parents[1] / 'rviz' / 'camera.rviz'


@pytest.fixture(scope='module')
def config():
    return yaml.safe_load(_CONFIG.read_text())['Visualization Manager']


def display(config, cls):
    (found,) = [d for d in config['Displays'] if d['Class'] == 'rviz_default_plugins/' + cls]
    return found


@pytest.mark.parametrize('cls', ['Image', 'Camera'])
def test_image_displays_are_best_effort(config, cls):
    """A reliable subscriber gets nothing from the camera's sensor-data QoS."""
    topic = display(config, cls)['Topic']
    assert topic['Value'] == '/camera/image_raw/compressed'
    assert topic['Reliability Policy'] == 'Best Effort'


def test_robot_model_from_the_running_urdf(config):
    """The latched /robot_description needs a transient-local subscriber."""
    robot = display(config, 'RobotModel')
    assert robot['Description Source'] == 'Topic'
    assert robot['Description Topic']['Value'] == '/robot_description'
    assert robot['Description Topic']['Durability Policy'] == 'Transient Local'


def test_view_only(config):
    """No tool that publishes: opening it on the arm's domain sends nothing."""
    tools = {t['Class'] for t in config['Tools']}
    assert tools <= {'rviz_default_plugins/Interact', 'rviz_default_plugins/MoveCamera'}
