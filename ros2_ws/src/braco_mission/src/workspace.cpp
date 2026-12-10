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

#include "braco_mission/workspace.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <string>

namespace braco_mission
{
namespace
{

std::string format_m(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.3f m", value);
  return text;
}

// Every key of `node` must be one of `allowed`: a misspelt key is an error, not a silent default.
void only_keys(
  const YAML::Node & node, const std::string & where, std::initializer_list<const char *> allowed)
{
  for (const auto & item : node) {
    const std::string key = item.first.as<std::string>();
    bool known = false;
    for (const char * name : allowed) {
      known = known || key == name;
    }
    if (!known) {
      std::string message = where;
      message.append(".").append(key).append(": unknown key");
      throw WorkspaceError(message);
    }
  }
}

YAML::Node map_at(const YAML::Node & parent, const char * key, const std::string & where)
{
  const YAML::Node node = parent[key];
  if (!node) {
    throw WorkspaceError(where + key + ": missing");
  }
  if (!node.IsMap()) {
    throw WorkspaceError(where + key + ": must be a map");
  }
  return node;
}

double number(const YAML::Node & node, const std::string & where)
{
  if (!node.IsScalar()) {
    throw WorkspaceError(where + ": must be a number");
  }
  double value = 0.0;
  try {
    value = node.as<double>();
  } catch (const YAML::Exception &) {
    throw WorkspaceError(where + ": must be a number");
  }
  if (!std::isfinite(value)) {
    throw WorkspaceError(where + ": must be finite");
  }
  return value;
}

double required(const YAML::Node & parent, const char * key, const std::string & where)
{
  const YAML::Node node = parent[key];
  if (!node) {
    throw WorkspaceError(where + "." + key + ": missing");
  }
  return number(node, where + "." + key);
}

// `parent[key]` when it is there, `fallback` otherwise.
double optional(
  const YAML::Node & parent, const char * key, const std::string & where, double fallback)
{
  const YAML::Node node = parent[key];
  return node ? number(node, where + "." + key) : fallback;
}

Quat quaternion(const YAML::Node & node, const std::string & where)
{
  if (!node.IsSequence() || node.size() != 4) {
    throw WorkspaceError(where + ": must be [x, y, z, w]");
  }
  const Quat q{number(node[0], where + "[0]"), number(node[1], where + "[1]"),
    number(node[2], where + "[2]"), number(node[3], where + "[3]")};
  if (std::abs(norm(q) - 1.0) > QUAT_NORM_TOLERANCE) {
    throw WorkspaceError(where + ": not a unit quaternion");
  }
  return normalized(q);
}

Reach parse_reach(const YAML::Node & root)
{
  Reach reach;
  const YAML::Node node = root["reach"];
  if (!node) {
    return reach;
  }
  if (!node.IsMap()) {
    throw WorkspaceError("reach: must be a map");
  }
  only_keys(node, "reach", {"min_radius_m", "max_radius_m", "min_z_m", "max_z_m"});
  reach.min_radius_m = optional(node, "min_radius_m", "reach", reach.min_radius_m);
  reach.max_radius_m = optional(node, "max_radius_m", "reach", reach.max_radius_m);
  reach.min_z_m = optional(node, "min_z_m", "reach", reach.min_z_m);
  reach.max_z_m = optional(node, "max_z_m", "reach", reach.max_z_m);
  if (reach.min_radius_m < 0.0 || reach.min_radius_m >= reach.max_radius_m) {
    throw WorkspaceError("reach: needs 0 <= min_radius_m < max_radius_m");
  }
  if (reach.min_z_m >= reach.max_z_m) {
    throw WorkspaceError("reach: needs min_z_m < max_z_m");
  }
  return reach;
}

Spot parse_spot(
  const YAML::Node & node, const std::string & where, const Quat & default_orientation,
  const Reach & reach)
{
  if (!node.IsMap()) {
    throw WorkspaceError(where + ": must be a map");
  }
  only_keys(node, where, {"x", "y", "z", "orientation"});
  Spot spot;
  spot.position = {required(node, "x", where), required(node, "y", where),
    required(node, "z", where)};
  spot.orientation = node["orientation"] ?
    quaternion(node["orientation"], where + ".orientation") : default_orientation;
  const std::string why = check_reach(reach, spot.position, 0.0);
  if (!why.empty()) {
    throw WorkspaceError(where + ": " + why);
  }
  return spot;
}

ObjectSpec parse_object(const YAML::Node & node, const std::string & where)
{
  if (!node.IsMap()) {
    throw WorkspaceError(where + ": must be a map");
  }
  only_keys(node, where,
    {"size_m", "grasp_height_m", "gripper_open", "gripper_closed", "max_velocity_scaling"});
  ObjectSpec object;
  const YAML::Node size = node["size_m"];
  if (!size || !size.IsSequence() || size.size() != 3) {
    throw WorkspaceError(where + ".size_m: must be [x, y, z]");
  }
  object.size_m = {number(size[0], where + ".size_m[0]"), number(size[1], where + ".size_m[1]"),
    number(size[2], where + ".size_m[2]")};
  if (object.size_m.x <= 0.0 || object.size_m.y <= 0.0 || object.size_m.z <= 0.0) {
    throw WorkspaceError(where + ".size_m: every side must be > 0");
  }
  object.grasp_height_m = required(node, "grasp_height_m", where);
  object.gripper_open = required(node, "gripper_open", where);
  object.gripper_closed = required(node, "gripper_closed", where);
  object.max_velocity_scaling = required(node, "max_velocity_scaling", where);
  if (object.gripper_closed < 0.0 || object.gripper_open > 1.0 ||
    object.gripper_closed >= object.gripper_open)
  {
    throw WorkspaceError(where + ": needs 0 <= gripper_closed < gripper_open <= 1");
  }
  if (object.max_velocity_scaling <= 0.0 || object.max_velocity_scaling > 1.0) {
    throw WorkspaceError(where + ".max_velocity_scaling: must be in (0, 1]");
  }
  return object;
}

// "a, b, c": the names of a map of spots or objects, for an "unknown name" message.
template<typename T>
std::string known_names(const std::map<std::string, T> & items)
{
  std::string names;
  for (const auto & item : items) {
    names += (names.empty() ? "" : ", ") + item.first;
  }
  return names;
}

Workspace parse_root(const YAML::Node & root)
{
  if (!root.IsMap()) {
    throw WorkspaceError("the file must be a map (frame, orientation, reach, spots, objects)");
  }
  only_keys(root, "workspace", {"frame", "orientation", "reach", "spots", "objects"});

  Workspace workspace;
  if (root["frame"]) {
    workspace.frame = root["frame"].as<std::string>("");
    if (workspace.frame.empty()) {
      throw WorkspaceError("frame: must be a frame name");
    }
  }
  const Quat default_orientation = root["orientation"] ?
    quaternion(root["orientation"], "orientation") : Quat{0.0, 0.0, 0.0, 0.0};
  workspace.reach = parse_reach(root);

  const YAML::Node spots = map_at(root, "spots", "");
  if (spots.size() == 0) {
    throw WorkspaceError("spots: at least one spot");
  }
  for (const auto & item : spots) {
    const std::string name = item.first.as<std::string>();
    workspace.spots[name] = parse_spot(
      item.second, "spots." + name, default_orientation, workspace.reach);
  }

  if (root["objects"]) {
    for (const auto & item : map_at(root, "objects", "")) {
      const std::string name = item.first.as<std::string>();
      workspace.objects[name] = parse_object(item.second, "objects." + name);
    }
  }
  return workspace;
}

}  // namespace

Workspace parse_workspace(const std::string & yaml_text)
{
  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception & e) {
    throw WorkspaceError(std::string("not YAML: ") + e.what());
  }
  return parse_root(root);
}

Workspace load_workspace(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile &) {
    throw WorkspaceError(path + ": cannot be read");
  } catch (const YAML::Exception & e) {
    throw WorkspaceError(path + ": not YAML: " + e.what());
  }
  try {
    return parse_root(root);
  } catch (const WorkspaceError & e) {
    throw WorkspaceError(path + ": " + e.what());
  }
}

std::string check_reach(const Reach & reach, const Vec3 & position, double approach_height_m)
{
  const double radius = std::hypot(position.x, position.y);
  if (radius < reach.min_radius_m) {
    return "too close to the arm's axis (" + format_m(radius) + " < " +
           format_m(reach.min_radius_m) + ")";
  }
  if (radius > reach.max_radius_m) {
    return "out of reach (" + format_m(radius) + " from the axis > " +
           format_m(reach.max_radius_m) + ")";
  }
  if (position.z < reach.min_z_m) {
    return "too low (z " + format_m(position.z) + " < " + format_m(reach.min_z_m) + ")";
  }
  const double top = position.z + approach_height_m;
  if (top > reach.max_z_m) {
    return "too high (z " + format_m(top) + " with the approach > " + format_m(reach.max_z_m) +
           ")";
  }
  return "";
}

std::string find_object(const Workspace & workspace, const std::string & name, ObjectSpec & object)
{
  if (name.empty()) {
    object = ObjectSpec{};
    return "";
  }
  const auto found = workspace.objects.find(name);
  if (found == workspace.objects.end()) {
    return "unknown object '" + name + "' (known: " + known_names(workspace.objects) + ")";
  }
  object = found->second;
  return "";
}

std::string spot_target(
  const Workspace & workspace, const std::string & name, const ObjectSpec & object,
  double approach_height_m, Pose & tcp)
{
  const auto found = workspace.spots.find(name);
  if (found == workspace.spots.end()) {
    return "unknown spot '" + name + "' (known: " + known_names(workspace.spots) + ")";
  }
  Pose target{found->second.position, found->second.orientation};
  target.position.z += object.grasp_height_m;
  const std::string why = check_reach(workspace.reach, target.position, approach_height_m);
  if (!why.empty()) {
    return "spot '" + name + "': " + why;
  }
  tcp = target;
  return "";
}

}  // namespace braco_mission
