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

// ActionGripper and ServiceGripper (include/braco_mission/ros_gripper.hpp).

#include "braco_mission/ros_gripper.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace braco_mission
{

namespace
{

// arm_driver tries a read once, for 30 ms, and a lost reply is normal: ask again. Its answer
// takes milliseconds; the wait is for the network between the PC and the Jetson.
constexpr int READ_ATTEMPTS = 3;
constexpr auto READ_TIMEOUT = 1s;
constexpr auto READ_PAUSE = 100ms;

std::chrono::duration<double> seconds(double s)
{
  return std::chrono::duration<double>(s);
}

const char * code_name(rclcpp_action::ResultCode code)
{
  switch (code) {
    case rclcpp_action::ResultCode::ABORTED: return "aborted";
    case rclcpp_action::ResultCode::CANCELED: return "canceled";
    default: return "no result";
  }
}

}  // namespace

// ---- ActionGripper ---------------------------------------------------------------------

ActionGripper::ActionGripper(rclcpp::Node & node, const GripperConfig & config)
: config_(config), client_(rclcpp_action::create_client<Command>(&node, config.action))
{
}

double ActionGripper::position(double fraction) const
{
  // This form gives the two ends exactly (1: open_position, 0: closed_position)
  return fraction * config_.open_position + (1.0 - fraction) * config_.closed_position;
}

bool ActionGripper::open(double fraction, std::string & message)
{
  double stopped_at = 0.0;
  return command(position(fraction), "open gripper", stopped_at, message);
}

bool ActionGripper::close(double fraction, Grasp & grasp, std::string & message)
{
  const double target = position(fraction);
  double stopped_at = 0.0;
  if (!command(target, "close gripper", stopped_at, message)) {return false;}
  if (std::isnan(stopped_at)) {
    grasp = Grasp::Unknown;
    return true;
  }
  // How far short of the target, toward open: positive when something kept the fingers apart
  const double opening = config_.open_position > config_.closed_position ? 1.0 : -1.0;
  const double short_of = (stopped_at - target) * opening;
  grasp = short_of > config_.held_margin_rad ? Grasp::Held : Grasp::Empty;
  return true;
}

bool ActionGripper::command(
  double position, const std::string & what, double & stopped_at, std::string & message)
{
  if (!client_->wait_for_action_server(2s)) {
    message = what + ": " + config_.action + " is not available";
    return false;
  }
  Command::Goal goal;
  goal.command.name = {config_.joint};
  goal.command.position = {position};
  auto sent = client_->async_send_goal(goal);
  if (sent.wait_for(seconds(config_.timeout_s)) != std::future_status::ready) {
    message = what + ": gripper_action_controller did not answer";
    return false;
  }
  const auto handle = sent.get();
  if (!handle) {
    message = what + ": refused by gripper_action_controller";
    return false;
  }
  auto done = client_->async_get_result(handle);
  if (done.wait_for(seconds(config_.timeout_s)) != std::future_status::ready) {
    client_->async_cancel_goal(handle);
    message = what + ": not done in " + std::to_string(config_.timeout_s) + " s";
    return false;
  }
  const auto & result = done.get();
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    message = what + ": " + code_name(result.code) + " by gripper_action_controller";
    return false;
  }
  const auto & state = result.result->state.position;
  stopped_at = state.empty() ? std::nan("") : state.front();
  return true;
}

// ---- ServiceGripper --------------------------------------------------------------------

ServiceGripper::ServiceGripper(rclcpp::Node & node, const GripperConfig & config)
: config_(config),
  client_(node.create_client<SetBool>(config.service)),
  read_client_(node.create_client<GetGripper>(config.read_service))
{
  if (!(config.empty_value >= 0 && config.empty_value < config.open_value &&
    config.open_value <= 100))
  {
    throw std::invalid_argument("gripper values must be 0 <= empty < open <= 100");
  }
}

bool ServiceGripper::ready(std::string & message)
{
  return read(message).has_value();
}

bool ServiceGripper::open(double, std::string & message)
{
  return set(false, "open gripper", message);
}

bool ServiceGripper::close(double, Grasp & grasp, std::string & message)
{
  if (!set(true, "close gripper", message)) {return false;}
  std::string why;
  const std::optional<int> value = read(why);
  if (!value) {
    // Not Unknown: the arm would carry on, over the table, without knowing what it holds
    message = "close gripper: " + why;
    return false;
  }
  if (*value >= config_.open_value) {
    // Not Held: the fingers never moved, and the arm would carry on without the object
    message = "close gripper: the gripper did not close (value " + std::to_string(*value) + ")";
    return false;
  }
  grasp = *value > config_.empty_value ? Grasp::Held : Grasp::Empty;
  return true;
}

std::optional<int> ServiceGripper::read(std::string & message)
{
  std::string why = config_.read_service + " is not available";
  if (read_client_->wait_for_service(2s)) {
    for (int attempt = 0; attempt < READ_ATTEMPTS; ++attempt) {
      if (attempt > 0) {std::this_thread::sleep_for(READ_PAUSE);}
      auto future = read_client_->async_send_request(std::make_shared<GetGripper::Request>());
      if (future.wait_for(READ_TIMEOUT) != std::future_status::ready) {
        read_client_->remove_pending_request(future);
        why = "arm_driver did not answer";
        continue;
      }
      const auto response = future.get();
      if (response->success) {return response->value;}
      why = response->message;
    }
  }
  message = "no gripper value: " + why;
  return std::nullopt;
}

bool ServiceGripper::set(bool closed, const std::string & what, std::string & message)
{
  if (!client_->wait_for_service(2s)) {
    message = what + ": " + config_.service + " is not available";
    return false;
  }
  auto request = std::make_shared<SetBool::Request>();
  request->data = closed;
  auto future = client_->async_send_request(request);
  if (future.wait_for(seconds(config_.timeout_s)) != std::future_status::ready) {
    message = what + ": arm_driver did not answer";
    return false;
  }
  const auto response = future.get();
  if (!response->success) {
    message = response->message;   // arm_driver says why: STOP latched, rest mode, serial
    return false;
  }
  std::this_thread::sleep_for(seconds(config_.settle_s));   // the gripper is still moving
  return true;
}

// ---- factory ---------------------------------------------------------------------------

std::unique_ptr<GripperBackend> make_gripper(rclcpp::Node & node, const GripperConfig & config)
{
  if (config.kind == "sim") {return std::make_unique<ActionGripper>(node, config);}
  if (config.kind == "real") {return std::make_unique<ServiceGripper>(node, config);}
  throw std::invalid_argument("gripper must be sim or real, not '" + config.kind + "'");
}

}  // namespace braco_mission
