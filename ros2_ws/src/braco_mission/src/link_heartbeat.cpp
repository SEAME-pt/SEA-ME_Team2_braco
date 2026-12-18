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

// link_heartbeat - the Pi's sign of life for arm_driver's link watchdog.
//
// Publishes an empty arm/heartbeat every 50 ms (20 Hz). arm_driver, on the Jetson, latches a STOP
// when the arm moves for web or mission (both on the Pi) and none came for heartbeat_timeout_ms
// (150 ms in braco.yaml): the cable to the Jetson is taken as lost. No logic here: arm_driver
// only uses the time each message arrives, on its own clock.

#include <chrono>
#include <cstdio>
#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"

namespace
{

// 3 beats per arm_driver timeout: a beat ~100 ms late (or one lost) still passes. The worst delay
// measured was ~20 ms (2026-12-15, Pi 5 at full CPU), so a 150 ms gap means something went wrong
constexpr std::chrono::milliseconds PERIOD{50};

class LinkHeartbeat : public rclcpp::Node
{
public:
  LinkHeartbeat()
  : Node("link_heartbeat")
  {
    pub_ = create_publisher<std_msgs::msg::Empty>("arm/heartbeat", 1);
    timer_ = create_wall_timer(PERIOD, [this]() {pub_->publish(std_msgs::msg::Empty());});
  }

private:
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  // Started without the cable, the DDS participant cannot be created and rclcpp throws: exit 1,
  // and mission.launch.py starts the node again (respawn)
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LinkHeartbeat>());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "link_heartbeat: %s\n", e.what());
  }
  return 1;
}
