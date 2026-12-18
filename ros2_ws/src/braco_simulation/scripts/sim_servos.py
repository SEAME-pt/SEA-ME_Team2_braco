#!/usr/bin/env python3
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
Release and lock the joints of the Gazebo arm, with arm_driver's services.

So the web page's release buttons work in simulation. Only the state is simulated: which joints
are free, and the refusal while the arm moves. Gazebo's arm does not fall and cannot be pushed,
there is no STOP latch or control owner here, and only the page refuses to move a free joint.

  pub  /arm/released_joints  braco_interfaces/ReleasedJoints, latched
  srv  /arm/release_joint    braco_interfaces/ReleaseJoint: free one joint, or lock it
  srv  /arm/release_servos   std_srvs/Trigger: free all six
  srv  /arm/power_on         std_srvs/Trigger: lock all six
  sub  /joint_states         is the arm moving

gazebo.launch.py starts it. Never on the real arm's domain: arm_driver has these names there.
"""

import math
import sys
import time

from braco_interfaces.msg import ReleasedJoints
from braco_interfaces.srv import ReleaseJoint
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
MOVING_DEG = 0.1        # a joint this far from its reference moves
REFERENCE_S = 0.25      # the reference's age: at 100 Hz two states in a row barely differ
STILL_S = 0.5           # still for this long = stopped, like arm_driver's watchdog (300 ms)
STATE_TIMEOUT_S = 1.0   # older /joint_states = not known


class Motion:
    """Tells whether the arm moves, from its joint angles in degrees."""

    def __init__(self):
        self._reference = None
        self._reference_time = 0.0
        self._last_state = -math.inf
        self._last_move = -math.inf

    def update(self, angles, now):
        self._last_state = now
        if self._reference is None:
            self._reference, self._reference_time = angles, now
            return
        moved = max(abs(a - r) for a, r in zip(angles, self._reference)) > MOVING_DEG
        if moved:
            self._last_move = now
        if moved or now - self._reference_time >= REFERENCE_S:
            self._reference, self._reference_time = angles, now

    def refusal(self, now):
        """Return why a joint cannot be released now, or None."""
        if now - self._last_state > STATE_TIMEOUT_S:
            return 'no /joint_states from Gazebo'
        if now - self._last_move < STILL_S:
            return 'the arm is moving'
        return None


class SimServos(Node):
    """The servos' torque, on or off, as arm_driver tells it."""

    def __init__(self, **kwargs):
        super().__init__('sim_servos', **kwargs)
        self.motion = Motion()
        self.released = [False] * len(JOINTS)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._released_pub = self.create_publisher(
            ReleasedJoints, '/arm/released_joints', latched)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.create_service(ReleaseJoint, '/arm/release_joint', self.on_release_joint)
        self.create_service(Trigger, '/arm/release_servos', self.on_release_servos)
        self.create_service(Trigger, '/arm/power_on', self.on_power_on)
        self._publish()

    def _publish(self):
        self._released_pub.publish(ReleasedJoints(released=self.released))

    def _set(self, released):
        if released != self.released:
            self.released = released
            self._publish()

    def on_joint_states(self, msg):
        named = dict(zip(msg.name, msg.position))
        if all(j in named for j in JOINTS):
            self.motion.update([math.degrees(named[j]) for j in JOINTS], time.monotonic())

    def _answer(self, response, what, refusal=None):
        response.success = refusal is None
        response.message = what if refusal is None else '%s refused: %s' % (what, refusal)
        if refusal is not None:
            self.get_logger().warning(response.message)
        return response

    def on_release_joint(self, request, response):
        what = '%s joint %d' % ('release' if request.release else 'lock', request.joint)
        if not 1 <= request.joint <= len(JOINTS):
            return self._answer(response, what, 'the joints are 1 to 6')
        refusal = self.motion.refusal(time.monotonic()) if request.release else None
        if refusal is None:
            released = list(self.released)
            released[request.joint - 1] = request.release
            self._set(released)
        return self._answer(response, what, refusal)

    def on_release_servos(self, _request, response):
        refusal = self.motion.refusal(time.monotonic())
        if refusal is None:
            self._set([True] * len(JOINTS))
        return self._answer(response, 'release servos', refusal)

    def on_power_on(self, _request, response):
        self._set([False] * len(JOINTS))
        return self._answer(response, 'power on')


def main():
    rclpy.init()
    node = SimServos()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C or the launch ending
    except Exception:
        # The same signal between two waits: rclpy then fails on the context it just shut down
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
