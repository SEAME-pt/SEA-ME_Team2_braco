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
Keep the lab bench scene and the arm's spawn pose in sync.

Checks that the default robot_x, robot_y, robot_z of launch/gazebo.launch.py put the arm's
pedestal (braco_description's URDF) on one table of worlds/lab_bench.sdf, inside its edges.
"""

import math
import os
import re
import xml.etree.ElementTree as ET

import pytest
import xacro

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# braco_description next to this package (ros2_ws/src/braco_description; /ws/src in the container)
DESCRIPTION_DIR = os.path.join(PACKAGE_DIR, '..', 'braco_description')


def floats(text):
    return [float(v) for v in text.split()]


def load_urdf():
    """Process braco_description's braco.urdf.xacro (gazebo:=true) from the source folder."""
    path = os.path.join(DESCRIPTION_DIR, 'urdf', 'braco.urdf.xacro')
    if not os.path.isfile(path):
        pytest.skip('braco_description not found next to braco_simulation')
    with open(path, encoding='utf-8') as f:
        text = f.read().replace('$(find braco_description)', DESCRIPTION_DIR)
    doc = xacro.parse(text)
    xacro.process_doc(doc, mappings={'gazebo': 'true'})
    return ET.fromstring(doc.toxml())


def test_arm_spawns_on_the_lab_bench_table():
    # The model's world frame is the table surface: robot_z must be the height of the table top,
    # and the default robot_x, robot_y must put the mount on one table, inside its edges (the
    # real arm stands 3 cm in from the rear edge, so not flush with it).
    # The tables are turned 90 deg in the world: their long side runs along x, along the gap.
    with open(os.path.join(PACKAGE_DIR, 'launch', 'gazebo.launch.py'), encoding='utf-8') as f:
        launch = f.read()

    def default(name):
        match = re.search(r"'%s', default_value='([^']+)'" % name, launch)
        assert match, name
        return float(match.group(1))

    table = ET.parse(os.path.join(PACKAGE_DIR, 'models', 'lab_table', 'model.sdf')).getroot()
    top = table.find(".//collision[@name='top_collision']")
    short_side, long_side, thickness = floats(top.find('geometry/box/size').text)
    assert floats(top.find('pose').text)[2] + thickness / 2 == pytest.approx(default('robot_z'))

    world = ET.parse(os.path.join(PACKAGE_DIR, 'worlds', 'lab_bench.sdf')).getroot()
    poses = {i.find('name').text: floats(i.find('pose').text) for i in world.iter('include')}
    centre = poses['lab_table_left']
    assert centre[5] == pytest.approx(math.pi / 2, abs=1e-3)
    assert poses['lab_table_right'][5] == pytest.approx(math.pi / 2, abs=1e-3)
    pedestal = load_urdf().find("link[@name='g_base']/visual[@name='pedestal']/geometry/box")
    pedestal_depth, pedestal_width, _ = floats(pedestal.get('size'))
    assert default('robot_x') - pedestal_depth / 2 >= centre[0] - long_side / 2
    assert default('robot_x') + pedestal_depth / 2 <= centre[0] + long_side / 2
    assert default('robot_y') - pedestal_width / 2 >= centre[1] - short_side / 2
    assert default('robot_y') + pedestal_width / 2 <= centre[1] + short_side / 2


def test_spots_are_on_a_table_and_within_the_arms_reach():
    # The pick and place marks (spot_*) sit on a table top, at its height, and 15 to 30 cm from the
    # arm's axis (robot_x, robot_y): the arm works there with the tool pointing down. They are
    # models of their own, not <include>s, so lab_bench_scene.py (which reads the tables) ignores
    # them.
    with open(os.path.join(PACKAGE_DIR, 'launch', 'gazebo.launch.py'), encoding='utf-8') as f:
        launch = f.read()

    def default(name):
        return float(re.search(r"'%s', default_value='([^']+)'" % name, launch).group(1))

    world = ET.parse(os.path.join(PACKAGE_DIR, 'worlds', 'lab_bench.sdf')).getroot()
    tables = {i.find('name').text: floats(i.find('pose').text)
              for i in world.iter('include') if i.find('name').text.startswith('lab_table')}
    table = ET.parse(os.path.join(PACKAGE_DIR, 'models', 'lab_table', 'model.sdf')).getroot()
    short_side, long_side, _ = floats(
        table.find(".//collision[@name='top_collision']/geometry/box/size").text)
    top = default('robot_z')
    marks = [m for m in world.findall('.//model') if m.get('name').startswith('spot_')]
    spots = {m.get('name'): floats(m.find('pose').text) for m in marks}
    assert sorted(spots) == ['spot_pk1', 'spot_pk2', 'spot_pl1', 'spot_pl2']
    for name, (x, y, z, _, _, _) in spots.items():
        # A thin disc just above the table top (the tables are turned 90 deg: their long side
        # runs along x, their short side along y), and no collision: only a look
        assert top < z < top + 0.005, name
        on_a_table = [t for t, (tx, ty, *_rest) in tables.items()
                      if abs(x - tx) < long_side / 2 and abs(y - ty) < short_side / 2]
        assert len(on_a_table) == 1, name
        reach = math.hypot(x - default('robot_x'), y - default('robot_y'))
        assert 0.15 < reach < 0.30, '%s is %.0f cm from the arm' % (name, reach * 100)
    for mark in marks:
        assert mark.find('.//collision') is None, mark.get('name')


def test_world_runs_the_systems_the_model_needs():
    # #123: the gripper's five mimic joints need a physics engine that enforces <mimic> (Bullet
    # Featherstone; DART does not), and the wrist camera renders only with the Sensors system.
    world = ET.parse(os.path.join(PACKAGE_DIR, 'worlds', 'lab_bench.sdf')).getroot()
    engine = world.find(".//plugin[@name='gz::sim::systems::Physics']/engine/filename")
    assert engine is not None and 'bullet-featherstone' in engine.text
    assert world.find(".//plugin[@name='gz::sim::systems::Sensors']") is not None
