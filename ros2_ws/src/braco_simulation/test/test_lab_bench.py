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
Keep the lab bench world and the workcell model in sync.

The model Gazebo spawns is braco_workcell's (the arm and the bench's tables, gazebo:=true); the
world file (worlds/lab_bench.sdf) has the floor, the light, the physics and the spots, with its
origin at the model's `world` frame (the table surface under the arm). Checks that

  * the arm's pedestal stands on the left table, inside its edges, and the floor is the table
    height below the table top
  * the spots are on a table top, within the arm's reach, and only a look
  * the world runs the systems the model needs
"""

import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(PACKAGE_DIR, 'worlds', 'lab_bench.sdf')
TABLES = ['lab_table_left', 'lab_table_right']


def floats(text):
    return [float(v) for v in text.split()]


@pytest.fixture(scope='module')
def model():
    """Return the model gazebo.launch.py spawns (braco_workcell, from the sourced workspace)."""
    path = os.path.join(get_package_share_directory('braco_workcell'), 'urdf',
                        'workcell.urdf.xacro')
    doc = xacro.process_file(path, mappings={'gazebo': 'true', 'gripper_actuated': 'true'})
    return ET.fromstring(doc.toxml())


@pytest.fixture(scope='module')
def world():
    return ET.parse(WORLD).getroot()


def table_tops(model):
    """{name: (centre x, y, z), (size x, y, z)} of each table's top, in the model's world."""
    tops = {}
    for joint in model.findall('joint'):
        child = joint.find('child').get('link')
        if child in TABLES:
            box = model.find("link[@name='%s']/collision/geometry/box" % child)
            tops[child] = (floats(joint.find('origin').get('xyz')), floats(box.get('size')))
    return tops


def on_top(x, y, top):
    (cx, cy, _), (sx, sy, _) = top
    return abs(x - cx) < sx / 2 and abs(y - cy) < sy / 2


def test_arm_stands_on_the_left_table(model, world):
    # The pedestal (the look of the real plate) inside the left table's edges: the real arm stands
    # 9 cm in from the rear edge and 8.75 cm from the gap.
    tops = table_tops(model)
    assert sorted(tops) == TABLES
    pedestal = model.find("link[@name='g_base']/visual[@name='pedestal']/geometry/box")
    depth, width, _ = floats(pedestal.get('size'))
    (cx, cy, cz), (sx, sy, sz) = tops['lab_table_left']
    assert cz + sz / 2 == pytest.approx(0.0)   # the top surface is the origin
    assert abs(cx) + depth / 2 <= sx / 2
    assert abs(cy) + width / 2 <= sy / 2
    # The floor: below the table top by the table's height (its legs reach it)
    floor = floats(world.find(".//model[@name='floor']/pose").text)
    leg = model.find("link[@name='lab_table_left']/visual[2]")
    leg_z = floats(leg.find('origin').get('xyz'))[2]
    leg_height = floats(leg.find('geometry/box').get('size'))[2]
    assert floor[2] == pytest.approx(cz + leg_z - leg_height / 2)


def test_spots_are_on_a_table_and_within_the_arms_reach(model, world):
    # The pick and place marks (spot_*) sit just above a table top, 15 to 30 cm from the arm's
    # axis (the origin): the arm works there with the tool pointing down. Only a look.
    tops = table_tops(model)
    marks = [m for m in world.findall('.//model') if m.get('name').startswith('spot_')]
    spots = {m.get('name'): floats(m.find('pose').text) for m in marks}
    assert sorted(spots) == ['spot_pk1', 'spot_pk2', 'spot_pl1', 'spot_pl2']
    for name, (x, y, z, _, _, _) in spots.items():
        assert 0 < z < 0.005, name
        assert len([t for t in tops.values() if on_top(x, y, t)]) == 1, name
        reach = math.hypot(x, y)
        assert 0.15 < reach < 0.30, '%s is %.0f cm from the arm' % (name, reach * 100)
    for mark in marks:
        assert mark.find('.//collision') is None, mark.get('name')


def test_world_has_no_tables_of_its_own(world):
    # The tables come with the model: a second copy here would be a second place to measure
    assert world.find('.//include') is None
    assert not [m for m in world.findall('.//model') if 'table' in m.get('name')]


def test_world_runs_the_systems_the_model_needs(world):
    # #123: the gripper's five mimic joints need a physics engine that enforces <mimic> (Bullet
    # Featherstone; DART does not), and the wrist camera renders only with the Sensors system.
    engine = world.find(".//plugin[@name='gz::sim::systems::Physics']/engine/filename")
    assert engine is not None and 'bullet-featherstone' in engine.text
    assert world.find(".//plugin[@name='gz::sim::systems::Sensors']") is not None
