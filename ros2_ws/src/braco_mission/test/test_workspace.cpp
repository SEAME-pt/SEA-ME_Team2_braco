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

// Unit tests of the workspace file (workspace.cpp): what a good file gives, every way a file is
// refused at load, and the name lookups a goal makes. No ROS.

#include <gtest/gtest.h>

#include <fstream>
#include <string>

#include "braco_mission/pick_and_place.hpp"
#include "braco_mission/workspace.hpp"

using braco_mission::check_reach;
using braco_mission::find_object;
using braco_mission::load_workspace;
using braco_mission::ObjectSpec;
using braco_mission::parse_workspace;
using braco_mission::Pose;
using braco_mission::Reach;
using braco_mission::spot_target;
using braco_mission::Workspace;
using braco_mission::WorkspaceError;

namespace
{

// Two spots like the bench's, one with its own orientation, and one object.
const char * GOOD =
  R"(
frame: base_link
orientation: [1.0, 0.0, 0.0, 0.0]
reach: {min_radius_m: 0.10, max_radius_m: 0.28, min_z_m: -0.027, max_z_m: 0.25}
spots:
  pk1: {x: 0.044, y: 0.247, z: -0.013}
  pl1: {x: 0.010, y: -0.232, z: -0.018, orientation: [0.0, 1.0, 0.0, 0.0]}
objects:
  cube:
    size_m: [0.03, 0.03, 0.03]
    grasp_height_m: 0.010
    gripper_open: 1.0
    gripper_closed: 0.2
    max_velocity_scaling: 0.1
)";

// The message of the WorkspaceError `yaml` throws; empty if it loads.
std::string refusal(const std::string & yaml)
{
  try {
    parse_workspace(yaml);
  } catch (const WorkspaceError & e) {
    return e.what();
  }
  return "";
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

std::string write_temp(const std::string & name, const std::string & text)
{
  const std::string path = testing::TempDir() + name;
  std::ofstream(path) << text;
  return path;
}

}  // namespace

// ---- a good file ---------------------------------------------------------------------------

TEST(Workspace, GoodFileGivesSpotsObjectsAndReach)
{
  const Workspace w = parse_workspace(GOOD);
  EXPECT_EQ(w.frame, "base_link");
  ASSERT_EQ(w.spots.size(), 2u);
  EXPECT_DOUBLE_EQ(w.spots.at("pk1").position.x, 0.044);
  EXPECT_DOUBLE_EQ(w.spots.at("pk1").position.y, 0.247);
  EXPECT_DOUBLE_EQ(w.spots.at("pk1").position.z, -0.013);
  // the file's default orientation, and a spot's own
  EXPECT_DOUBLE_EQ(w.spots.at("pk1").orientation.x, 1.0);
  EXPECT_DOUBLE_EQ(w.spots.at("pl1").orientation.y, 1.0);
  ASSERT_EQ(w.objects.size(), 1u);
  const ObjectSpec & cube = w.objects.at("cube");
  EXPECT_DOUBLE_EQ(cube.size_m.z, 0.03);
  EXPECT_DOUBLE_EQ(cube.grasp_height_m, 0.010);
  EXPECT_DOUBLE_EQ(cube.gripper_closed, 0.2);
  EXPECT_DOUBLE_EQ(cube.max_velocity_scaling, 0.1);
  EXPECT_DOUBLE_EQ(w.reach.max_radius_m, 0.28);
}

TEST(Workspace, OnlySpotsTakesTheDefaults)
{
  const Workspace w = parse_workspace("spots: {a: {x: 0.2, y: 0.0, z: 0.0}}");
  EXPECT_EQ(w.frame, "base_link");
  EXPECT_TRUE(w.objects.empty());
  EXPECT_DOUBLE_EQ(w.reach.max_radius_m, Reach{}.max_radius_m);
  // no orientation anywhere: position only
  const auto & q = w.spots.at("a").orientation;
  EXPECT_EQ(q.x + q.y + q.z + q.w, 0.0);
}

TEST(Workspace, AlmostUnitQuaternionIsNormalized)
{
  const Workspace w = parse_workspace(
    "spots: {a: {x: 0.2, y: 0.0, z: 0.0, orientation: [0.0, 0.0, 0.0, 1.0005]}}");
  EXPECT_DOUBLE_EQ(w.spots.at("a").orientation.w, 1.0);
}

// ---- refused at load -------------------------------------------------------------------------

struct Bad
{
  const char * yaml;
  const char * why;   // part of the message
};

class WorkspaceRefused : public testing::TestWithParam<Bad> {};

TEST_P(WorkspaceRefused, SaysWhy)
{
  const std::string message = refusal(GetParam().yaml);
  EXPECT_TRUE(contains(message, GetParam().why)) << "message: '" << message << "'";
}

INSTANTIATE_TEST_SUITE_P(
  EveryCheck, WorkspaceRefused, testing::Values(
    Bad{"spots: [", "not YAML"},
    Bad{"- a\n- b", "must be a map"},
    Bad{"spot: {}", "workspace.spot: unknown key"},
    Bad{"frame: base_link", "spots: missing"},
    Bad{"spots: [1, 2]", "spots: must be a map"},
    Bad{"spots: {}", "at least one spot"},
    Bad{"frame: ''\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "frame: must be a frame name"},
    Bad{"spots: {a: {x: 0.2, y: 0.0}}", "spots.a.z: missing"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: high}}", "spots.a.z: must be a number"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: [1]}}", "spots.a.z: must be a number"},
    Bad{"spots: {a: {x: .nan, y: 0.0, z: 0.0}}", "spots.a.x: must be finite"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: 0.0, w: 1}}", "spots.a.w: unknown key"},
    Bad{"spots: {a: 3}", "spots.a: must be a map"},
    Bad{"spots: {a: {x: 0.5, y: 0.0, z: 0.0}}", "spots.a: out of reach"},
    Bad{"spots: {a: {x: 0.01, y: 0.0, z: 0.0}}", "spots.a: too close"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: -0.05}}", "spots.a: too low"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: 0.3}}", "spots.a: too high"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: 0.0, orientation: [0, 0, 1]}}", "must be [x, y, z, w]"},
    Bad{"spots: {a: {x: 0.2, y: 0.0, z: 0.0, orientation: [0, 0, 0, 2]}}", "not a unit"},
    Bad{"orientation: [0, 0, 0, 0]\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "not a unit"},
    Bad{"reach: 1\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "reach: must be a map"},
    Bad{"reach: {max_radius: 1}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "unknown key"},
    Bad{"reach: {min_radius_m: 0.3}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "min_radius_m <"},
    Bad{"reach: {min_radius_m: -0.1}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "0 <= min_radius"},
    Bad{"reach: {min_z_m: 0.3}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "min_z_m < max_z_m"},
    Bad{"objects: []\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "objects: must be a map"},
    Bad{"objects: {c: 1}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}", "objects.c: must be a map"},
    Bad{"objects: {c: {colour: red}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "objects.c.colour: unknown key"},
    Bad{"objects: {c: {grasp_height_m: 0}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "objects.c.size_m: must be [x, y, z]"},
    Bad{"objects: {c: {size_m: [0.03, 0, 0.03]}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "every side must be > 0"},
    Bad{"objects: {c: {size_m: [0.03, 0.03, 0.03]}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "objects.c.grasp_height_m: missing"},
    Bad{"objects: {c: {size_m: [0.03, 0.03, 0.03], grasp_height_m: 0.0, gripper_open: 0.2, "
      "gripper_closed: 0.5, max_velocity_scaling: 0.1}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "gripper_closed < gripper_open"},
    Bad{"objects: {c: {size_m: [0.03, 0.03, 0.03], grasp_height_m: 0.0, gripper_open: 1.5, "
      "gripper_closed: 0.5, max_velocity_scaling: 0.1}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "gripper_open <= 1"},
    Bad{"objects: {c: {size_m: [0.03, 0.03, 0.03], grasp_height_m: 0.0, gripper_open: 1.0, "
      "gripper_closed: 0.5, max_velocity_scaling: 0}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "max_velocity_scaling: must be in (0, 1]"},
    Bad{"objects: {c: {size_m: [0.03, 0.03, 0.03], grasp_height_m: 0.0, gripper_open: 1.0, "
      "gripper_closed: 0.5, max_velocity_scaling: 1.5}}\nspots: {a: {x: 0.2, y: 0.0, z: 0.0}}",
      "max_velocity_scaling: must be in (0, 1]"}));

// ---- the file on disk ------------------------------------------------------------------------

TEST(Workspace, LoadsAFile)
{
  const Workspace w = load_workspace(write_temp("workspace_good.yaml", GOOD));
  EXPECT_EQ(w.spots.size(), 2u);
}

TEST(Workspace, MissingFileIsRefused)
{
  try {
    load_workspace("/nonexistent/workspace.yaml");
    FAIL() << "a missing file loaded";
  } catch (const WorkspaceError & e) {
    EXPECT_TRUE(contains(e.what(), "/nonexistent/workspace.yaml: cannot be read")) << e.what();
  }
}

TEST(Workspace, BadFileSaysWhichFile)
{
  const std::string bad = write_temp("workspace_bad.yaml", "spots: {}");
  const std::string not_yaml = write_temp("workspace_not_yaml.yaml", "spots: [");
  try {
    load_workspace(bad);
    FAIL() << "a bad file loaded";
  } catch (const WorkspaceError & e) {
    EXPECT_TRUE(contains(e.what(), bad + ": spots: at least one spot")) << e.what();
  }
  try {
    load_workspace(not_yaml);
    FAIL() << "a file that is not YAML loaded";
  } catch (const WorkspaceError & e) {
    EXPECT_TRUE(contains(e.what(), not_yaml + ": not YAML")) << e.what();
  }
}

// ---- reach -----------------------------------------------------------------------------------

TEST(CheckReach, InsideIsFine)
{
  EXPECT_EQ(check_reach(Reach{}, {0.2, 0.1, 0.0}, 0.05), "");
}

TEST(CheckReach, EachLimit)
{
  EXPECT_TRUE(contains(check_reach(Reach{}, {0.05, 0.0, 0.0}, 0.0), "too close"));
  EXPECT_TRUE(contains(check_reach(Reach{}, {0.2, 0.2, 0.0}, 0.0), "out of reach (0.283 m"));
  EXPECT_TRUE(contains(check_reach(Reach{}, {0.2, 0.0, -0.03}, 0.0), "too low"));
  // in alone, out with the approach above it
  EXPECT_EQ(check_reach(Reach{}, {0.2, 0.0, 0.2}, 0.0), "");
  EXPECT_TRUE(contains(check_reach(Reach{}, {0.2, 0.0, 0.2}, 0.1), "too high (z 0.300 m"));
}

// ---- names in a goal -------------------------------------------------------------------------

TEST(FindObject, EmptyNameIsTheDefaults)
{
  ObjectSpec object;
  object.grasp_height_m = 0.5;
  EXPECT_EQ(find_object(parse_workspace(GOOD), "", object), "");
  EXPECT_DOUBLE_EQ(object.grasp_height_m, ObjectSpec{}.grasp_height_m);
  EXPECT_DOUBLE_EQ(object.max_velocity_scaling, 1.0);
}

TEST(FindObject, KnownAndUnknown)
{
  const Workspace w = parse_workspace(GOOD);
  ObjectSpec object;
  EXPECT_EQ(find_object(w, "cube", object), "");
  EXPECT_DOUBLE_EQ(object.grasp_height_m, 0.010);
  EXPECT_EQ(find_object(w, "ball", object), "unknown object 'ball' (known: cube)");
}

TEST(SpotTarget, RaisedByTheGraspHeight)
{
  const Workspace w = parse_workspace(GOOD);
  Pose tcp{};
  EXPECT_EQ(spot_target(w, "pk1", w.objects.at("cube"), 0.05, tcp), "");
  EXPECT_DOUBLE_EQ(tcp.position.x, 0.044);
  EXPECT_DOUBLE_EQ(tcp.position.z, -0.013 + 0.010);
  EXPECT_DOUBLE_EQ(tcp.orientation.x, 1.0);
}

TEST(SpotTarget, UnknownSpotListsTheNames)
{
  Pose tcp{};
  EXPECT_EQ(spot_target(parse_workspace(GOOD), "pk9", ObjectSpec{}, 0.05, tcp),
    "unknown spot 'pk9' (known: pk1, pl1)");
}

TEST(SpotTarget, OutOfReachWithTheObjectAndApproachIsRefused)
{
  const Workspace w = parse_workspace(GOOD);
  ObjectSpec tall;
  tall.grasp_height_m = 0.2;
  Pose tcp{};
  tcp.position.x = 9.0;
  const std::string why = spot_target(w, "pk1", tall, 0.1, tcp);
  EXPECT_TRUE(contains(why, "spot 'pk1': too high")) << why;
  EXPECT_DOUBLE_EQ(tcp.position.x, 9.0);   // untouched on a refusal
}

// ---- the package's config/workspace.yaml ----------------------------------------------------

TEST(PackageWorkspace, LoadsWithTheMeasuredSpots)
{
  const Workspace w = load_workspace(WORKSPACE_YAML);
  EXPECT_EQ(w.frame, "base_link");
  for (const char * name : {"pk1", "pk2", "pl1", "pl2"}) {
    EXPECT_EQ(w.spots.count(name), 1u) << name;
  }
  EXPECT_EQ(w.objects.count("block"), 1u);
}

TEST(PackageWorkspace, EveryObjectReachesEverySpot)
{
  // With the default approach height: any pick to any place can run
  const double approach_m = braco_mission::PickPlaceRequest{}.approach_height_m;
  const Workspace w = load_workspace(WORKSPACE_YAML);
  for (const auto & object : w.objects) {
    for (const auto & spot : w.spots) {
      Pose tcp{};
      EXPECT_EQ(spot_target(w, spot.first, object.second, approach_m, tcp), "")
        << object.first << " at " << spot.first;
    }
  }
}
