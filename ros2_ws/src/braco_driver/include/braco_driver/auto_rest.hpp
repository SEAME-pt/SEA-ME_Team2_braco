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

// AutoRest - when temperature_monitor puts the arm to rest
// (docs/decisions/ADR-0003-rest-per-temp.md).
//
// Confirmation: the reply to GET_SERVO_TEMPS has no checksum, so one wrong byte can look like a
// hot servo. A joint counts as hot only after CONFIRM_READINGS plausible readings in a row at
// TEMP_HOT_C or above (two readings, about 2 s apart: a servo does not cool that fast). A reading
// that is missing or implausible (invalid()) starts the count again. Until then the reading is
// reported at Warm: its real value is shown, but nothing acts on it.
//
// An episode starts with the first confirmed hot joint and ends when every joint is below
// REARM_BELOW_C. The gap between the two is hysteresis: a servo hovering at 64/65 C
// (1 C steps, one reading every 2 s) stays in one episode instead of starting a new one, and a
// new park, on every upward crossing. The arm is put to rest once per episode: an operator who
// resumes a hot arm on purpose (make resume) is not overruled on every reading. Leaving rest is
// never automatic. No ROS, so it is unit tested.

#ifndef BRACO_DRIVER__AUTO_REST_HPP_
#define BRACO_DRIVER__AUTO_REST_HPP_

#include <algorithm>
#include <array>
#include <cstddef>

#include "mycobot.hpp"

namespace braco_driver
{

class AutoRest
{
public:
  // A hot episode ends only when the hottest joint is below this: really cooled down.
  static constexpr int REARM_BELOW_C = 60;
  static_assert(
    mycobot::TEMP_WARM_C < REARM_BELOW_C && REARM_BELOW_C < mycobot::TEMP_HOT_C,
    "REARM_BELOW_C must lie between TEMP_WARM_C and TEMP_HOT_C");

  // Plausible readings in a row at TEMP_HOT_C or above before a joint counts as hot.
  static constexpr int CONFIRM_READINGS = 2;

  using Joints = std::array<int, 6>;   // J1..J6

  // One plausible reading (mycobot::plausibleTemps). True when the arm must be put to rest now.
  bool update(const mycobot::ServoTemps & temps)
  {
    discarded_.fill(0);
    int hottest = 0;
    for (size_t j = 0; j < temps.size(); ++j) {
      hottest = std::max(hottest, temps[j]);
      if (temps[j] >= mycobot::TEMP_HOT_C) {
        if (streak_[j] == 0) {first_[j] = temps[j];}
        streak_[j] = std::min(streak_[j] + 1, CONFIRM_READINGS);
      } else {
        dropPending(j);
        streak_[j] = 0;
      }
    }
    temps_ = temps;

    if (hottest < REARM_BELOW_C) {
      episode_ = false;
      return false;
    }
    if (level() != mycobot::TempLevel::Hot || episode_) {return false;}
    episode_ = true;
    return true;
  }

  // The reading is missing or implausible: hot readings so far are no longer in a row.
  void invalid()
  {
    discarded_.fill(0);
    for (size_t j = 0; j < streak_.size(); ++j) {
      dropPending(j);
      streak_[j] = 0;
    }
  }

  // The rest request could not be sent: try again on the next confirmed hot reading.
  void retry() {episode_ = false;}

  // True while the current episode already put the arm to rest.
  bool active() const {return episode_;}

  // True if joint `j` (0..5) is confirmed hot.
  bool hot(size_t j) const {return streak_[j] >= CONFIRM_READINGS;}

  // Level of joint `j` (0..5) in the last reading: Hot only when confirmed, else at most Warm.
  mycobot::TempLevel jointLevel(size_t j) const
  {
    if (hot(j)) {return mycobot::TempLevel::Hot;}
    return temps_[j] >= mycobot::TEMP_WARM_C ? mycobot::TempLevel::Warm :
           mycobot::TempLevel::Normal;
  }

  // Level of the last reading: the highest jointLevel().
  mycobot::TempLevel level() const
  {
    auto worst = mycobot::TempLevel::Normal;
    for (size_t j = 0; j < temps_.size(); ++j) {
      worst = std::max(worst, jointLevel(j));
    }
    return worst;
  }

  // Joint (1..6) that sets level(): the hottest confirmed hot joint at Hot, else the hottest
  // joint (the first one on a tie, like mycobot::evaluateTemps).
  int hottestJoint() const
  {
    const bool at_hot = level() == mycobot::TempLevel::Hot;
    size_t best = temps_.size();
    for (size_t j = 0; j < temps_.size(); ++j) {
      if (at_hot && !hot(j)) {continue;}
      if (best == temps_.size() || temps_[j] > temps_[best]) {best = j;}
    }
    return static_cast<int>(best) + 1;
  }

  // Joints whose unconfirmed hot reading the last update() or invalid() dropped: the celsius of
  // that reading, 0 for the others.
  const Joints & discarded() const {return discarded_;}

private:
  void dropPending(size_t j)
  {
    if (streak_[j] > 0 && streak_[j] < CONFIRM_READINGS) {discarded_[j] = first_[j];}
  }

  bool episode_ = false;
  Joints streak_{};      // hot readings in a row, per joint (stops at CONFIRM_READINGS)
  Joints first_{};       // celsius of the first reading of the streak
  Joints discarded_{};
  mycobot::ServoTemps temps_{};   // last plausible reading
};

}  // namespace braco_driver

#endif  // BRACO_DRIVER__AUTO_REST_HPP_
