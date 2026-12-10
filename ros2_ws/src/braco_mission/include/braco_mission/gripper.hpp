// Copyright 2026 SEA:ME Team 2
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// GripperBackend: the gripper calls of pick_and_place, so the sequence is unit tested with a
// fake (no ROS), like ArmBackend for the arm. Two implementations, chosen by a launch argument:
//   Gazebo:   gripper_action_controller, control_msgs/action/ParallelGripperCommand; it says
//             where the fingers stopped, so it tells a held object from an empty close
//   real arm: /arm/set_gripper (std_srvs/SetBool) on arm_driver, open or closed only, then
//             /arm/get_gripper to read how open the fingers stayed. Closing is refused while a
//             STOP is latched or in rest mode (ADR-0005)
//
// Openings are fractions, 0 closed .. 1 fully open (the objects of the workspace file): each
// gripper maps them to its own units.

#ifndef BRACO_MISSION__GRIPPER_HPP_
#define BRACO_MISSION__GRIPPER_HPP_

#include <string>

namespace braco_mission
{

// What the gripper tells after a close.
enum class Grasp
{
  Held,      // it stopped short of the commanded opening: something is between the fingers
  Empty,     // it got to the commanded opening: nothing is between the fingers
  Unknown,   // it cannot tell: the gripper gave no position
};

class GripperBackend
{
public:
  virtual ~GripperBackend() = default;

  // Whether a close will be able to tell the grasp; asked before a goal moves anything. False:
  // `message` says why, and the goal does not start.
  virtual bool ready(std::string & message)
  {
    (void)message;
    return true;
  }
  // Open to `fraction` and wait until it is there. False: `message` says why.
  virtual bool open(double fraction, std::string & message) = 0;
  // Close toward `fraction` and wait until it stops: on an object it stalls before getting
  // there, which is a success. `grasp` says whether it holds something. False: `message` says
  // why, and `grasp` is not set.
  virtual bool close(double fraction, Grasp & grasp, std::string & message) = 0;
};

}  // namespace braco_mission

#endif  // BRACO_MISSION__GRIPPER_HPP_
