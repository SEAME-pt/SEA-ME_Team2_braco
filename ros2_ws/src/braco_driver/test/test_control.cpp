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

// Unit tests of the control owner and of the auto-rest decision: no ROS, no arm.

#include <gtest/gtest.h>

#include <chrono>

#include "braco_driver/auto_rest.hpp"
#include "braco_driver/control.hpp"

using namespace std::chrono_literals;
using braco_driver::AutoRest;
using braco_driver::ControlLease;
using mycobot::TEMP_HOT_C;
using mycobot::TEMP_WARM_C;

namespace
{

const ControlLease::Clock::time_point T0{};

// A plausible reading: every joint at 30 C except J`joint` (1..6) at `celsius`
mycobot::ServoTemps at(int celsius, int joint = 4)
{
  mycobot::ServoTemps temps{30, 30, 30, 30, 30, 30};
  temps[joint - 1] = celsius;
  return temps;
}

// Two readings at `celsius` (one confirms the other): true if the second asked for rest
bool sustained(AutoRest & rest, int celsius, int joint = 4)
{
  EXPECT_FALSE(rest.update(at(celsius, joint)));
  return rest.update(at(celsius, joint));
}

}  // namespace

TEST(ControlLease, StartsFreeAndAcceptsNobody)
{
  ControlLease lease;
  EXPECT_EQ(lease.owner(), "");
  EXPECT_FALSE(lease.accepts("web"));
  EXPECT_FALSE(lease.accepts(""));
}

TEST(ControlLease, FreeIsTaken)
{
  ControlLease lease;
  const auto r = lease.take("web", false, T0);
  EXPECT_TRUE(r.success);
  EXPECT_EQ(r.owner, "web");
  EXPECT_EQ(r.previous, "");
  EXPECT_TRUE(lease.accepts("web"));
  EXPECT_FALSE(lease.accepts("joystick"));
}

TEST(ControlLease, OtherWithoutForceIsRefused)
{
  ControlLease lease;
  lease.take("web", false, T0);
  const auto r = lease.take("joystick", false, T0 + 1s);
  EXPECT_FALSE(r.success);
  EXPECT_EQ(r.owner, "web");
  EXPECT_TRUE(lease.accepts("web"));
}

TEST(ControlLease, ForceChangesOwner)
{
  ControlLease lease;
  lease.take("web", false, T0);
  const auto r = lease.take("joystick", true, T0 + 1s);
  EXPECT_TRUE(r.success);
  EXPECT_EQ(r.owner, "joystick");
  EXPECT_EQ(r.previous, "web");
  EXPECT_FALSE(lease.accepts("web"));
}

TEST(ControlLease, OwnerTakingAgainKeepsIt)
{
  ControlLease lease;
  lease.take("web", false, T0);
  const auto r = lease.take("web", false, T0 + 4s);
  EXPECT_TRUE(r.success);
  EXPECT_EQ(r.previous, "web");
  // The second take renewed the lease
  EXPECT_EQ(lease.expireIdle(T0 + 8s, 5s), "");
}

TEST(ControlLease, EmptySourceNeverTakes)
{
  ControlLease lease;
  EXPECT_FALSE(lease.take("", true, T0).success);
  EXPECT_EQ(lease.owner(), "");
}

TEST(ControlLease, IdleOwnerIsReleased)
{
  ControlLease lease;
  lease.take("joystick", false, T0);
  lease.touch(T0 + 3s);
  EXPECT_EQ(lease.expireIdle(T0 + 7s, 5s), "");   // 4 s since the last motion
  EXPECT_EQ(lease.expireIdle(T0 + 9s, 5s), "joystick");
  EXPECT_EQ(lease.owner(), "");
  EXPECT_EQ(lease.expireIdle(T0 + 20s, 5s), "");   // already free
}

TEST(ControlLease, OnlyTheOwnerReleases)
{
  ControlLease lease;
  lease.take("web", false, T0);
  EXPECT_FALSE(lease.release("joystick"));
  EXPECT_FALSE(lease.release(""));
  EXPECT_EQ(lease.owner(), "web");
  EXPECT_TRUE(lease.release("web"));
  EXPECT_EQ(lease.owner(), "");
  EXPECT_FALSE(lease.release("web"));
}

TEST(ControlLease, ClearFreesWhoeverHoldsIt)
{
  ControlLease lease;
  EXPECT_EQ(lease.clear(), "");   // already free
  lease.take("web", false, T0);
  EXPECT_EQ(lease.clear(), "web");
  EXPECT_EQ(lease.owner(), "");
  EXPECT_FALSE(lease.accepts("web"));
}

TEST(AutoRest, RestsOncePerHotEpisode)
{
  AutoRest rest;
  EXPECT_FALSE(rest.update(at(40)));
  EXPECT_FALSE(rest.update(at(TEMP_WARM_C)));
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));
  EXPECT_TRUE(rest.active());
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Hot);
  EXPECT_EQ(rest.hottestJoint(), 4);
  // Still hot (for example after make resume): not again
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C)));
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C + 3)));
}

TEST(AutoRest, IsolatedSpikeIsOnlyWarm)
{
  AutoRest rest;
  EXPECT_FALSE(rest.update(at(40)));
  EXPECT_FALSE(rest.update(at(99)));   // one wrong byte, still in the plausible range
  EXPECT_FALSE(rest.active());
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Warm);
  EXPECT_EQ(rest.jointLevel(3), mycobot::TempLevel::Warm);
  EXPECT_EQ(rest.hottestJoint(), 4);
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{}));

  EXPECT_FALSE(rest.update(at(40)));   // the next reading is normal: the spike is dropped
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Normal);
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{0, 0, 0, 99, 0, 0}));
  EXPECT_FALSE(rest.update(at(40)));
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{}));   // reported once
}

TEST(AutoRest, SustainedHotIsConfirmed)
{
  AutoRest rest;
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C + 1)));
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Warm);
  EXPECT_TRUE(rest.update(at(TEMP_HOT_C + 2)));
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Hot);
  EXPECT_EQ(rest.jointLevel(3), mycobot::TempLevel::Hot);
  EXPECT_EQ(rest.jointLevel(0), mycobot::TempLevel::Normal);
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{}));
}

TEST(AutoRest, SpikeNormalSpikeIsNeverHot)
{
  AutoRest rest;
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(rest.update(at(90)));
    EXPECT_FALSE(rest.update(at(35)));
    EXPECT_NE(rest.level(), mycobot::TempLevel::Hot);
  }
  EXPECT_FALSE(rest.active());
}

TEST(AutoRest, ConfirmationIsPerJoint)
{
  AutoRest rest;
  // J2 and then J5 hot: two different joints, neither confirmed
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C, 2)));
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C, 5)));
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Warm);
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{0, TEMP_HOT_C, 0, 0, 0, 0}));
  EXPECT_FALSE(rest.active());
  // J5 again: confirmed. J3 hotter but unconfirmed: J5 is the hot joint
  mycobot::ServoTemps temps = at(TEMP_HOT_C, 5);
  temps[2] = 80;
  EXPECT_TRUE(rest.update(temps));
  EXPECT_EQ(rest.hottestJoint(), 5);
  EXPECT_EQ(rest.jointLevel(2), mycobot::TempLevel::Warm);
}

TEST(AutoRest, InvalidReadingDropsThePendingConfirmation)
{
  AutoRest rest;
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C)));
  rest.invalid();
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{0, 0, 0, TEMP_HOT_C, 0, 0}));
  EXPECT_FALSE(rest.update(at(TEMP_HOT_C)));   // counts from one again
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{}));
  EXPECT_EQ(rest.level(), mycobot::TempLevel::Warm);
  EXPECT_TRUE(rest.update(at(TEMP_HOT_C)));
  // Confirmed and then an invalid reading: nothing pending to drop, the episode goes on
  rest.invalid();
  EXPECT_EQ(rest.discarded(), (AutoRest::Joints{}));
  EXPECT_TRUE(rest.active());
  EXPECT_FALSE(sustained(rest, TEMP_HOT_C));
}

TEST(AutoRest, HoveringAtTheThresholdIsOneEpisode)
{
  AutoRest rest;
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));
  // 65, 64, 65, 64, 65...: the reading jitters, the arm has not cooled down
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(rest.update(at(TEMP_HOT_C - 1)));
    EXPECT_TRUE(rest.active());
    EXPECT_FALSE(rest.update(at(TEMP_HOT_C)));
  }
  // Anywhere between REARM_BELOW_C and TEMP_HOT_C keeps the episode
  EXPECT_FALSE(rest.update(at(AutoRest::REARM_BELOW_C)));
  EXPECT_FALSE(sustained(rest, TEMP_HOT_C));
}

TEST(AutoRest, EpisodeEndsOnlyBelowRearm)
{
  AutoRest rest;
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));
  EXPECT_FALSE(rest.update(at(AutoRest::REARM_BELOW_C - 1)));
  EXPECT_FALSE(rest.active());
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));   // cooled down and hot again: a new episode
}

TEST(AutoRest, NoEpisodeBelowHot)
{
  AutoRest rest;
  // Warming up from cold: nothing until TEMP_HOT_C, twice
  for (int c = AutoRest::REARM_BELOW_C; c < TEMP_HOT_C; ++c) {
    EXPECT_FALSE(rest.update(at(c)));
    EXPECT_FALSE(rest.active());
  }
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));
}

TEST(AutoRest, RetryAfterAFailedRequest)
{
  AutoRest rest;
  EXPECT_TRUE(sustained(rest, TEMP_HOT_C));
  rest.retry();
  EXPECT_TRUE(rest.update(at(TEMP_HOT_C)));   // still confirmed: asks again at once
}
