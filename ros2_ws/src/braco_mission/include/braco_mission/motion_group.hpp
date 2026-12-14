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

// MotionGroup: the MoveIt 2 calls of MoveToPoseNode, so tests can fake them (no ROS, no MoveIt).
// MoveItMotionGroup (moveit_motion_group.hpp) implements it with MoveGroupInterface.

#ifndef BRACO_MISSION__MOTION_GROUP_HPP_
#define BRACO_MISSION__MOTION_GROUP_HPP_

#include <string>
#include <vector>

#include "braco_mission/cartesian.hpp"
#include "braco_mission/pose_math.hpp"

namespace braco_mission
{

struct MotionConfig
{
  std::string group = "arm";
  std::string end_effector = "tcp";
  double velocity_scaling = 0.1;       // ADR-0004
  double max_velocity_scaling = 0.7;   // the most a goal may ask for (set_velocity)
  double acceleration_scaling = 0.1;   // ADR-0004
  double planning_time_s = 5.0;
  double state_timeout_s = 1.0;        // wait for the current robot state
  // Point-to-point plans keep `elbow_joint` at or below `elbow_max_rad` along the whole path
  // (a path constraint). Most poses on the bench have two IK solutions: elbow up (joint3 near
  // -100 deg) and folded over the arm (joint3 near +100 deg). KDL picks one at random; from the
  // folded one the straight lines of pick and place cannot go down, and getting there is a
  // long move the real arm lags on (#148). Straight lines are not constrained: they keep the
  // solution they start from.
  std::string elbow_joint = "joint3";
  double elbow_max_rad = 0.35;         // 20 deg: zero (0) passes, the folded solution does not
};

class MotionGroup
{
public:
  virtual ~MotionGroup() = default;

  virtual std::string planning_frame() const = 0;
  // Plan from the current state to `goal`, its position only when `position_only`.
  virtual bool plan(const Pose & goal, bool position_only) = 0;
  // Straight lines through `waypoints`, timed with the scaling; fraction < 0: `message` says why.
  virtual CartesianPlan plan_cartesian(
    const std::vector<Pose> & waypoints, double eef_step, std::string & message) = 0;
  // Execute the last plan of either kind.
  virtual bool execute() = 0;
  virtual void stop() = 0;
  // Plans from now on run at no more than `cap` velocity scaling: the lower of `cap` and
  // MotionConfig::velocity_scaling (an object of pick and place). 1: back to the config's.
  virtual void set_velocity_cap(double cap) = 0;
  // Plans from now on run at `scaling`, between MotionConfig::velocity_scaling and
  // max_velocity_scaling (a goal's own speed), with the same acceleration scaling. 0: back to
  // MotionConfig's scalings.
  virtual void set_velocity(double scaling) = 0;
};

}  // namespace braco_mission

#endif  // BRACO_MISSION__MOTION_GROUP_HPP_
