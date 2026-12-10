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

// ActionGripper and ServiceGripper against a fake gripper_action_controller and fake
// /arm/set_gripper and /arm/get_gripper, served by a test node in the same executor.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "braco_mission/ros_gripper.hpp"

using namespace std::chrono_literals;
using braco_mission::ActionGripper;
using braco_mission::Grasp;
using braco_mission::GripperConfig;
using braco_mission::ServiceGripper;
using braco_mission::make_gripper;
using Command = ActionGripper::Command;
using CommandHandle = rclcpp_action::ServerGoalHandle<Command>;
using GetGripper = ServiceGripper::GetGripper;
using SetBool = ServiceGripper::SetBool;

namespace
{

// How the fake gripper_action_controller ends a goal
enum class Answer {Succeed, Abort, Reject, Hang};

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

class RosGripperTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("gripper_under_test");
    helper_ = std::make_shared<rclcpp::Node>("gripper_test");
    config_.timeout_s = 0.5;
    config_.settle_s = 0.0;
    // Names of their own: a simulation running on the same domain serves the default ones
    config_.action = "/gripper_test/gripper_cmd";
    config_.service = "/gripper_test/set_gripper";
    config_.read_service = "/gripper_test/get_gripper";
  }

  void TearDown() override
  {
    if (executor_) {executor_->cancel();}
    if (spinner_.joinable()) {spinner_.join();}
  }

  void spin()
  {
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    spinner_ = std::thread([this] {executor_->spin();});
  }

  // The fake gripper_action_controller: records the commanded positions, answers `answer_`
  void serve_action()
  {
    server_ = rclcpp_action::create_server<Command>(
      helper_, config_.action,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Command::Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        names_ = goal->command.name;
        positions_.push_back(goal->command.position.at(0));
        if (answer_ == Answer::Reject) {return rclcpp_action::GoalResponse::REJECT;}
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<CommandHandle>) {
        ++cancels_;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<CommandHandle> goal) {
        auto result = std::make_shared<Command::Result>();
        if (answer_ == Answer::Succeed) {
          // Where the joint stopped: at the command, unless `stops_at_` says; none if !says_
          const double commanded = goal->get_goal()->command.position.at(0);
          const double at = std::isnan(stops_at_.load()) ? commanded : stops_at_.load();
          if (says_) {result->state.position = {at};}
          result->reached_goal = at == commanded;
          result->stalled = at != commanded;
          goal->succeed(result);
        } else if (answer_ == Answer::Abort) {
          goal->abort(result);
        } else {
          hanging_ = goal;   // never ends on its own
        }
      });
  }

  // The fake /arm/set_gripper: records the requests, answers `granted_`
  void serve_service()
  {
    service_ = helper_->create_service<SetBool>(
      config_.service,
      [this](const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        requests_.push_back(request->data);
        response->success = granted_;
        response->message = granted_ ? "" : "set gripper refused: STOP latched";
      });
  }

  // The fake /arm/get_gripper: no valid reply to the first `failed_reads_`, then `value_`
  void serve_read()
  {
    read_service_ = helper_->create_service<GetGripper>(
      config_.read_service,
      [this](const GetGripper::Request::SharedPtr, GetGripper::Response::SharedPtr response) {
        response->success = ++reads_ > failed_reads_;
        if (response->success) {
          response->value = static_cast<uint8_t>(value_);
        } else {
          response->message = "read gripper failed: no valid reply from the arm";
        }
      });
  }

  // Close on the fake services, with the gripper reading `value` after it
  bool close_reading(int value, Grasp & grasp, std::string & message)
  {
    value_ = value;
    ServiceGripper gripper(*node_, config_);
    serve_service();
    serve_read();
    spin();
    return gripper.close(0.0, grasp, message);
  }

  std::vector<double> positions()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return positions_;
  }

  std::vector<bool> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr helper_;
  GripperConfig config_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;

  std::atomic<Answer> answer_{Answer::Succeed};
  // Where the joint stops (an object between the fingers); NaN: at the command
  std::atomic<double> stops_at_{std::nan("")};
  std::atomic<bool> says_{true};   // the result has the joint's state
  std::atomic<bool> granted_{true};
  std::atomic<int> cancels_{0};
  rclcpp_action::Server<Command>::SharedPtr server_;
  std::shared_ptr<CommandHandle> hanging_;
  rclcpp::Service<SetBool>::SharedPtr service_;
  std::atomic<int> value_{1};
  std::atomic<int> failed_reads_{0};
  std::atomic<int> reads_{0};
  rclcpp::Service<GetGripper>::SharedPtr read_service_;
  std::mutex mutex_;
  std::vector<std::string> names_;
  std::vector<double> positions_;
  std::vector<bool> requests_;
};

}  // namespace

// ---- factory ---------------------------------------------------------------------------

TEST_F(RosGripperTest, FactoryBuildsTheNamedGripper)
{
  config_.kind = "sim";
  EXPECT_NE(dynamic_cast<ActionGripper *>(make_gripper(*node_, config_).get()), nullptr);
  config_.kind = "real";
  EXPECT_NE(dynamic_cast<ServiceGripper *>(make_gripper(*node_, config_).get()), nullptr);
}

TEST_F(RosGripperTest, FactoryRefusesAnUnknownKind)
{
  config_.kind = "magnet";
  EXPECT_THROW(make_gripper(*node_, config_), std::invalid_argument);
}

// ---- ActionGripper (Gazebo) ------------------------------------------------------------

TEST_F(RosGripperTest, ActionGripperCommandsTheMasterJoint)
{
  config_.open_position = 0.15;
  config_.closed_position = -0.74;
  ActionGripper gripper(*node_, config_);
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_TRUE(gripper.open(1.0, message)) << message;
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(positions(), (std::vector<double>{0.15, -0.74}));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(names_, std::vector<std::string>{"gripper_controller"});
}

TEST_F(RosGripperTest, ActionGripperAbortedIsAFailure)
{
  ActionGripper gripper(*node_, config_);
  answer_ = Answer::Abort;
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Held;
  EXPECT_FALSE(gripper.close(0.0, grasp, message));
  EXPECT_TRUE(contains(message, "close gripper: aborted")) << message;
  EXPECT_EQ(grasp, Grasp::Held);   // not set on a failure
}

TEST_F(RosGripperTest, ActionGripperRejectedIsAFailure)
{
  ActionGripper gripper(*node_, config_);
  answer_ = Answer::Reject;
  serve_action();
  spin();
  std::string message;
  EXPECT_FALSE(gripper.open(1.0, message));
  EXPECT_TRUE(contains(message, "refused")) << message;
}

TEST_F(RosGripperTest, ActionGripperTimesOutAndCancels)
{
  ActionGripper gripper(*node_, config_);
  answer_ = Answer::Hang;
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_FALSE(gripper.close(0.0, grasp, message));
  EXPECT_TRUE(contains(message, "not done in")) << message;
  for (int i = 0; i < 50 && cancels_ == 0; ++i) {
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(cancels_, 1);
}

TEST_F(RosGripperTest, ActionGripperWithoutControllerFails)
{
  ActionGripper gripper(*node_, config_);
  spin();
  std::string message;
  EXPECT_FALSE(gripper.open(1.0, message));
  EXPECT_TRUE(contains(message, "is not available")) << message;
}

TEST_F(RosGripperTest, ActionGripperMapsFractionsOnTheJoint)
{
  config_.open_position = 0.15;
  config_.closed_position = -0.74;
  ActionGripper gripper(*node_, config_);
  EXPECT_DOUBLE_EQ(gripper.position(1.0), 0.15);
  EXPECT_DOUBLE_EQ(gripper.position(0.0), -0.74);
  EXPECT_DOUBLE_EQ(gripper.position(0.5), -0.295);
}

TEST_F(RosGripperTest, ActionGripperStoppedShortOfTheCloseHoldsTheObject)
{
  config_.open_position = 0.15;
  config_.closed_position = -0.74;
  ActionGripper gripper(*node_, config_);
  stops_at_ = -0.30;   // a block between the fingers
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(grasp, Grasp::Held);
}

TEST_F(RosGripperTest, ActionGripperAtTheCloseHoldsNothing)
{
  config_.open_position = 0.15;
  config_.closed_position = -0.74;
  ActionGripper gripper(*node_, config_);
  stops_at_ = -0.72;   // within held_margin_rad of the command: nothing in between
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(grasp, Grasp::Empty);
}

TEST_F(RosGripperTest, ActionGripperWithTheOpeningReversedStillTells)
{
  // A gripper whose joint grows when it closes
  config_.open_position = 0.0;
  config_.closed_position = 0.8;
  ActionGripper gripper(*node_, config_);
  stops_at_ = 0.4;
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(grasp, Grasp::Held);
}

TEST_F(RosGripperTest, ActionGripperWithoutStateCannotTell)
{
  ActionGripper gripper(*node_, config_);
  says_ = false;
  serve_action();
  spin();
  std::string message;
  Grasp grasp = Grasp::Held;
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(grasp, Grasp::Unknown);
}

// ---- ServiceGripper (real arm) ---------------------------------------------------------

TEST_F(RosGripperTest, ServiceGripperClosesWithTrue)
{
  ServiceGripper gripper(*node_, config_);
  serve_service();
  serve_read();
  spin();
  std::string message;
  Grasp grasp = Grasp::Held;
  EXPECT_TRUE(gripper.open(1.0, message)) << message;
  EXPECT_EQ(reads_, 0);   // only a close is checked
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_EQ(requests(), (std::vector<bool>{false, true}));
}

// What each value after a close means, the limits included
struct Reading
{
  int value;
  bool closes;
  Grasp grasp;
};

class ServiceGripperReads : public RosGripperTest, public ::testing::WithParamInterface<Reading>
{
};

TEST_P(ServiceGripperReads, TellTheGrasp)
{
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_EQ(close_reading(GetParam().value, grasp, message), GetParam().closes) << message;
  EXPECT_EQ(grasp, GetParam().grasp);
  if (!GetParam().closes) {EXPECT_TRUE(contains(message, "did not close")) << message;}
}

INSTANTIATE_TEST_SUITE_P(
  Values, ServiceGripperReads, ::testing::Values(
    Reading{1, true, Grasp::Empty}, Reading{10, true, Grasp::Empty},
    Reading{11, true, Grasp::Held}, Reading{59, true, Grasp::Held},
    Reading{89, true, Grasp::Held},
    // Still open: the command was lost. A failure, and the grasp is not set
    Reading{90, false, Grasp::Unknown}, Reading{98, false, Grasp::Unknown}));

TEST_F(RosGripperTest, ServiceGripperReadsAgainAfterALostReply)
{
  failed_reads_ = 2;
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_TRUE(close_reading(59, grasp, message)) << message;
  EXPECT_EQ(grasp, Grasp::Held);
  EXPECT_EQ(reads_, 3);
}

TEST_F(RosGripperTest, ServiceGripperWithoutAValueFailsTheClose)
{
  failed_reads_ = 100;
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_FALSE(close_reading(59, grasp, message));
  EXPECT_EQ(
    message, "close gripper: no gripper value: read gripper failed: no valid reply from the arm");
  EXPECT_EQ(reads_, 3);   // it gives up
}

TEST_F(RosGripperTest, ServiceGripperIsReadyWhenItGivesAValue)
{
  ServiceGripper gripper(*node_, config_);
  serve_service();
  serve_read();
  spin();
  std::string message;
  EXPECT_TRUE(gripper.ready(message)) << message;
  EXPECT_TRUE(requests().empty());   // it only reads
  failed_reads_ = 100;
  EXPECT_FALSE(gripper.ready(message));
  EXPECT_TRUE(contains(message, "no gripper value")) << message;
}

// An arm_driver from before /arm/get_gripper: the real arm moved with one on 2026-12-10
TEST_F(RosGripperTest, ServiceGripperWithAnOlderDriverIsNotReady)
{
  ServiceGripper gripper(*node_, config_);
  serve_service();   // no /arm/get_gripper
  spin();
  std::string message;
  EXPECT_FALSE(gripper.ready(message));
  EXPECT_TRUE(contains(message, "is not available")) << message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_FALSE(gripper.close(0.0, grasp, message));
  EXPECT_TRUE(contains(message, "is not available")) << message;
}

TEST_F(RosGripperTest, ServiceGripperRefusesBadValues)
{
  config_.kind = "real";
  config_.empty_value = 90;
  EXPECT_THROW(make_gripper(*node_, config_), std::invalid_argument);
  config_.empty_value = -1;
  EXPECT_THROW(make_gripper(*node_, config_), std::invalid_argument);
  config_.empty_value = 10;
  config_.open_value = 101;
  EXPECT_THROW(make_gripper(*node_, config_), std::invalid_argument);
}

TEST_F(RosGripperTest, ServiceGripperWaitsForTheGripperToMove)
{
  config_.settle_s = 0.3;
  ServiceGripper gripper(*node_, config_);
  serve_service();
  serve_read();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_TRUE(gripper.close(0.0, grasp, message)) << message;
  EXPECT_GE(std::chrono::steady_clock::now() - start, 300ms);
}

TEST_F(RosGripperTest, ServiceGripperRefusalSaysWhy)
{
  ServiceGripper gripper(*node_, config_);
  granted_ = false;
  serve_service();
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_FALSE(gripper.close(0.0, grasp, message));
  EXPECT_EQ(message, "set gripper refused: STOP latched");
}

TEST_F(RosGripperTest, ServiceGripperWithoutDriverFails)
{
  ServiceGripper gripper(*node_, config_);
  spin();
  std::string message;
  Grasp grasp = Grasp::Unknown;
  EXPECT_FALSE(gripper.close(0.0, grasp, message));
  EXPECT_TRUE(contains(message, "is not available")) << message;
}
