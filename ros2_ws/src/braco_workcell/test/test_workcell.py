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
Keep the workcell model what the lab bench is.

Processes workcell.urdf.xacro (braco_description comes from the sourced workspace) and checks that

  * it is still one tree with `world` as its root, the arm included and unchanged
  * the arguments of braco.urdf.xacro still reach the arm (gazebo, real_arm)
  * both tables hang from g_base, which is at the world's origin, their top surface at world
    z = 0 (the table under the arm)
  * only g_base is fixed to `world`: Gazebo's Bullet Featherstone physics drops the pose of a
    second link fixed to the world
  * the arm's G-base stands inside the left table's top and not on the right one
  * the gap between the tables is the measured one, and the arm is the measured distance from it
"""

import os
import xml.etree.ElementTree as ET

import pytest
import xacro

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORKCELL = os.path.join(PACKAGE_DIR, 'urdf', 'workcell.urdf.xacro')
TABLES = ['lab_table_left', 'lab_table_right']
GAP = 0.010            # measured, 2026-11-30 (the xacro's table_gap)
ARM_FROM_GAP = 0.0875  # measured, 2026-11-30 (the xacro's arm_from_gap)


def load_workcell(**mappings):
    doc = xacro.process_file(WORKCELL, mappings=mappings)
    return ET.fromstring(doc.toxml())


def floats(text):
    return [float(v) for v in text.split()]


def joint_to(robot, child):
    return next(j for j in robot.findall('joint') if j.find('child').get('link') == child)


def top_box(robot, table):
    """Centre (in world: g_base is at its origin) and size of a table's top collision box."""
    centre = floats(joint_to(robot, table).find('origin').get('xyz'))
    size = floats(robot.find("link[@name='%s']/collision/geometry/box" % table).get('size'))
    return centre, size


def test_one_tree_rooted_at_world():
    robot = load_workcell()
    links = {link.get('name') for link in robot.findall('link')}
    children = [j.find('child').get('link') for j in robot.findall('joint')]
    assert len(children) == len(set(children))
    assert links - set(children) == {'world'}
    assert robot.get('name') == 'braco'   # the SRDF's robot name


def test_only_g_base_is_fixed_to_world():
    # Bullet Featherstone (Gazebo) builds the model as one tree with one link fixed to the world:
    # a table fixed to `world` too appeared at the origin. g_base at the origin: the tables'
    # poses relative to it are their poses in `world`.
    robot = load_workcell()
    to_world = [j for j in robot.findall('joint') if j.find('parent').get('link') == 'world']
    assert [j.find('child').get('link') for j in to_world] == ['g_base']
    origin = to_world[0].find('origin')
    assert floats(origin.get('xyz')) == [0, 0, 0] and floats(origin.get('rpy')) == [0, 0, 0]


def test_the_arm_is_included():
    robot = load_workcell()
    links = {link.get('name') for link in robot.findall('link')}
    assert {'g_base', 'base_link', 'link6', 'tool0', 'tcp', 'camera_optical_frame'} <= links
    assert joint_to(robot, 'g_base').find('parent').get('link') == 'world'


HARDWARE = [('gazebo', 'gz_ros2_control/GazeboSimSystem'),
            ('real_arm', 'braco_hardware/BracoSystem')]


@pytest.mark.parametrize('mapping, plugin', HARDWARE)
def test_arguments_reach_the_arm(mapping, plugin):
    assert load_workcell().find('ros2_control') is None
    hardware = load_workcell(**{mapping: 'true'}).find('ros2_control/hardware/plugin')
    assert hardware is not None and hardware.text.strip() == plugin


@pytest.mark.parametrize('table', TABLES)
def test_table_hangs_from_g_base_with_its_top_at_zero(table):
    robot = load_workcell()
    joint = joint_to(robot, table)
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'g_base'
    centre, size = top_box(robot, table)
    assert centre[2] + size[2] / 2 == pytest.approx(0.0)


def test_arm_stands_on_the_left_table_only():
    robot = load_workcell()
    g_base = robot.find("link[@name='g_base']/collision/geometry/box")
    half_x, half_y = (v / 2 for v in floats(g_base.get('size'))[:2])
    under = []
    for table in TABLES:
        (cx, cy, _), (sx, sy, _) = top_box(robot, table)
        if (abs(cx) + half_x <= sx / 2 and abs(cy) + half_y <= sy / 2):
            under.append(table)
    assert under == ['lab_table_left']


def test_gap_and_arm_distance_are_the_measured_ones():
    robot = load_workcell()
    (_, left_y, _), (_, left_w, _) = top_box(robot, 'lab_table_left')
    (_, right_y, _), (_, right_w, _) = top_box(robot, 'lab_table_right')
    left_edge = left_y - left_w / 2
    right_edge = right_y + right_w / 2
    assert left_edge - right_edge == pytest.approx(GAP)
    assert -(left_edge + right_edge) / 2 == pytest.approx(ARM_FROM_GAP)
