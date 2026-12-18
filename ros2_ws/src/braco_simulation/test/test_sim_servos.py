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
sim_servos.py: the release services of the Gazebo arm, called over ROS by a client node.

On its own ROS domain (ament_add_ros_isolated_pytest_test): the names are arm_driver's.
"""

import math
from pathlib import Path
import sys
import time

from braco_interfaces.msg import ReleasedJoints
from braco_interfaces.srv import ReleaseJoint
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import sim_servos  # noqa: E402, I100, I202

NONE = [False] * 6
ALL = [True] * 6


# ---- Is the arm moving --------------------------------------------------------------


def feed(motion, start, seconds, deg_per_s=0.0, angle=0.0):
    """Feed joint2 at 100 Hz, as Gazebo does; return the time and angle it ends at."""
    for i in range(int(seconds * 100) + 1):
        motion.update([0.0, angle + deg_per_s * i / 100, 0.0, 0.0, 0.0, 0.0], start + i / 100)
    return start + seconds, angle + deg_per_s * seconds


def test_unknown_without_joint_states():
    motion = sim_servos.Motion()
    assert 'joint_states' in motion.refusal(0.0)
    now, _ = feed(motion, 10.0, 1.0)
    assert motion.refusal(now) is None
    assert 'joint_states' in motion.refusal(now + sim_servos.STATE_TIMEOUT_S + 0.1)


@pytest.mark.parametrize('speed', [1.0, 30.0])
def test_slow_and_fast_moves_count_until_the_arm_is_still(speed):
    """1 deg/s is 0.01 deg between two states: too little to see in consecutive ones."""
    motion = sim_servos.Motion()
    now, angle = feed(motion, 10.0, 1.0, speed)
    assert motion.refusal(now) == 'the arm is moving'
    now, _ = feed(motion, now, sim_servos.STILL_S + 0.1, angle=angle)
    assert motion.refusal(now) is None


def test_jitter_is_not_a_move():
    motion = sim_servos.Motion()
    for i in range(200):
        motion.update([0.02 * (i % 2)] * 6, i / 100)
    assert motion.refusal(2.0) is None


# ---- The node -------------------------------------------------------------------------


class World:
    """sim_servos and a client in one executor; the client keeps what is published."""

    def __init__(self):
        self.servos = sim_servos.SimServos()
        self.client = Node('client')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.servos)
        self.executor.add_node(self.client)
        self.seen = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.client.create_subscription(
            ReleasedJoints, '/arm/released_joints',
            lambda m: self.seen.append(list(m.released)), latched)
        self.states = self.client.create_publisher(JointState, '/joint_states', 10)
        self.one = self.client.create_client(ReleaseJoint, '/arm/release_joint')
        self.all = self.client.create_client(Trigger, '/arm/release_servos')
        self.power = self.client.create_client(Trigger, '/arm/power_on')

    def call(self, client, **request):
        assert client.wait_for_service(timeout_sec=10.0)
        future = client.call_async(client.srv_type.Request(**request))
        self.executor.spin_until_future_complete(future, timeout_sec=10.0)
        return future.result()

    def until(self, predicate):
        end = time.monotonic() + 10.0
        while not predicate() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        return predicate()

    def still(self):
        """Give the node fresh states of an arm that does not move."""
        self.servos.motion = sim_servos.Motion()
        self.servos.motion.update([0.0] * 6, time.monotonic())

    def moving(self):
        self.still()
        self.servos.motion.update([5.0] * 6, time.monotonic())

    def close(self):
        self.executor.shutdown()
        self.client.destroy_node()
        self.servos.destroy_node()


@pytest.fixture
def world():
    rclpy.init()
    w = World()
    yield w
    w.close()
    rclpy.shutdown()


def test_release_and_lock_one_joint(world):
    assert world.until(lambda: world.seen == [NONE])  # latched, and nothing free at the start
    world.still()
    r = world.call(world.one, joint=4, release=True)
    assert (r.success, r.message) == (True, 'release joint 4')
    only_4 = [False, False, False, True, False, False]
    assert world.until(lambda: world.seen[-1] == only_4)
    r = world.call(world.one, joint=4, release=False)
    assert (r.success, r.message) == (True, 'lock joint 4')
    assert world.until(lambda: world.seen == [NONE, only_4, NONE])


def test_release_all_then_power_on(world):
    world.still()
    assert world.call(world.all).success
    assert world.until(lambda: world.seen and world.seen[-1] == ALL)
    assert world.call(world.power).success
    assert world.until(lambda: world.seen[-1] == NONE)


def test_release_refused_while_the_arm_moves(world):
    world.moving()
    for r in (world.call(world.one, joint=1, release=True), world.call(world.all)):
        assert not r.success
        assert r.message.endswith('refused: the arm is moving')
    assert world.servos.released == NONE
    assert world.call(world.one, joint=1, release=False).success  # locking always works


def test_release_refused_without_joint_states(world):
    r = world.call(world.all)
    assert not r.success and 'joint_states' in r.message


@pytest.mark.parametrize('joint', [0, 7])
def test_wrong_joint(world, joint):
    world.still()
    r = world.call(world.one, joint=joint, release=True)
    assert not r.success and '1 to 6' in r.message
    assert world.servos.released == NONE


def test_joint_states_feed_the_motion(world):
    """By name and in radians, whatever the order; a message without the six is ignored."""
    def publish(degrees, names=tuple(reversed(sim_servos.JOINTS))):
        world.states.publish(JointState(name=list(names),
                                        position=[math.radians(d) for d in degrees]))

    def refusal():
        return world.servos.motion.refusal(time.monotonic())

    assert world.until(lambda: world.states.get_subscription_count() > 0)
    publish([0.0], ['gripper_controller'])
    world.executor.spin_once(timeout_sec=0.2)
    assert 'joint_states' in refusal()
    publish([0.0] * 6)
    assert world.until(lambda: refusal() is None)
    publish([0.0, 0.0, 0.0, 0.0, 3.0, 0.0])
    assert world.until(lambda: refusal() == 'the arm is moving')


def test_main_ends_with_the_launch(monkeypatch):
    """Ctrl+C, also when rclpy was between two waits and fails on the context it shut down."""
    def interrupted(_node):
        raise KeyboardInterrupt

    def shut_down(_node):
        rclpy.shutdown()
        raise RuntimeError('the given context is not valid')

    for spin in (interrupted, shut_down):
        monkeypatch.setattr(rclpy, 'spin', spin)
        assert sim_servos.main() is None
        assert not rclpy.ok()


def test_main_does_not_hide_a_failure(monkeypatch):
    def broken(_node):
        raise RuntimeError('broken')

    monkeypatch.setattr(rclpy, 'spin', broken)
    with pytest.raises(RuntimeError, match='broken'):
        sim_servos.main()
    assert not rclpy.ok()
