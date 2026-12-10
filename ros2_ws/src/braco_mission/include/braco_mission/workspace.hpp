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

// workspace: the named spots and objects of pick and place, read from a YAML file
// (config/workspace.yaml), so a goal asks for "pk1 to pl2 with the cube" instead of coordinates.
//
//   spots    the tcp over a mark on the bench, measured in `frame` (base_link: x, y as measured,
//            z the tip with the fingers closed). Orientation optional: the file's default, or
//            position only when there is none.
//   objects  how to grasp each object: the grasp height (tcp above the spot), the gripper
//            commands as a fraction (0 closed, 1 open: each gripper maps it to its own units),
//            and a velocity scaling cap while it is held.
//   reach    where the arm can work, in `frame`: a spot (and its approach above it) outside is
//            refused before anything moves. MoveIt still has the last word on what it can plan.
//
// The file is checked whole when it is loaded: a typo in a key, a missing value or a spot out of
// reach is an error at start, not in the middle of a goal. No ROS: the node turns a spot into a
// PoseStamped in `frame`, and TF brings it to the planning frame.

#ifndef BRACO_MISSION__WORKSPACE_HPP_
#define BRACO_MISSION__WORKSPACE_HPP_

#include <map>
#include <stdexcept>
#include <string>

#include "braco_mission/pose_math.hpp"

namespace braco_mission
{

struct Spot
{
  Vec3 position{0.0, 0.0, 0.0};
  Quat orientation{0.0, 0.0, 0.0, 0.0};   // all 0: position only
};

struct ObjectSpec
{
  Vec3 size_m{0.0, 0.0, 0.0};             // x, y, z of its box; documentation and the bench scene
  double grasp_height_m = 0.0;            // tcp this far above the spot, at the grasp and release
  double gripper_open = 1.0;              // fraction: 0 closed, 1 fully open
  double gripper_closed = 0.0;            // what is commanded to hold it; it stalls on the object
  double max_velocity_scaling = 1.0;      // (0, 1]: a cap on the node's scaling; 1: no cap
};

struct Reach
{
  double min_radius_m = 0.10;             // closer to joint 1's axis: the arm folds on itself
  double max_radius_m = 0.28;             // the myCobot 280's reach
  double min_z_m = -0.027;                // table top (-0.032 in base_link) + TABLE_MARGIN_MM
  double max_z_m = 0.25;
};

struct Workspace
{
  std::string frame = "base_link";
  std::map<std::string, Spot> spots;
  std::map<std::string, ObjectSpec> objects;
  Reach reach;
};

// A workspace file that cannot be used: the message says which key and why.
class WorkspaceError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// Read and check a workspace. Throws WorkspaceError.
Workspace parse_workspace(const std::string & yaml_text);
Workspace load_workspace(const std::string & path);

// Why `position` (and `approach_height_m` above it) is out of `reach`; empty when it is in.
std::string check_reach(const Reach & reach, const Vec3 & position, double approach_height_m);

// The object called `name`: the defaults of ObjectSpec when `name` is empty. Empty when found,
// otherwise why not (the known names listed).
std::string find_object(const Workspace & workspace, const std::string & name, ObjectSpec & object);

// The tcp target for spot `name` holding `object`: the spot raised by its grasp height, in
// `workspace.frame`, checked against the reach with `approach_height_m` above it. Empty when
// it can be used, otherwise why not.
std::string spot_target(
  const Workspace & workspace, const std::string & name, const ObjectSpec & object,
  double approach_height_m, Pose & tcp);

}  // namespace braco_mission

#endif  // BRACO_MISSION__WORKSPACE_HPP_
