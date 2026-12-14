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

// MoveToPoseNode with a fake MotionGroup: a test node in the same executor sends the action
// goals, serves /arm/take_control and publishes static TF (world -> tcp, world -> table).

#include <gtest/gtest.h>
#include <sys/wait.h>

#include <optional>   // cpplint takes it for a C header: it must come first

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "braco_mission/move_to_pose_node.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;
using braco_interfaces::srv::TakeControl;
using braco_mission::CartesianPlan;
using braco_mission::MotionConfig;
using braco_mission::MotionGroup;
using braco_mission::MoveToPoseNode;
using braco_mission::Pose;
using MoveToPose = braco_interfaces::action::MoveToPose;
using MoveCartesian = braco_interfaces::action::MoveCartesian;
using PickAndPlace = braco_interfaces::action::PickAndPlace;
using GripperCommand = braco_mission::ActionGripper::Command;
namespace stage = braco_mission::stage;
using rclcpp_action::ResultCode;

namespace
{

const Pose TCP{{0.15, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}};   // world -> tcp
constexpr double TABLE_X = 1.0;                              // world -> table

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

// Records every call; plans and executes unless told otherwise. With `hold`, execute() waits
// for stop() or release().
class FakeMotionGroup : public MotionGroup
{
public:
  std::atomic<bool> plans{true};
  std::atomic<bool> executes{true};
  std::atomic<bool> hold{false};
  std::atomic<double> fraction{1.0};
  std::atomic<int> stops{0};

  std::string planning_frame() const override {return "world";}

  bool plan(const Pose & goal, bool position_only) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    planned_.push_back(goal);
    position_only_.push_back(position_only);
    return plans;
  }

  CartesianPlan plan_cartesian(
    const std::vector<Pose> & waypoints, double eef_step, std::string & message) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    eef_step_ = eef_step;
    planned_.insert(planned_.end(), waypoints.begin(), waypoints.end());
    CartesianPlan out;
    out.fraction = fraction;
    if (out.fraction < 0.0) {
      message = "TOTG failed";
    } else {
      out.tcp_path = {TCP.position, waypoints.back().position};
    }
    return out;
  }

  bool execute() override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ++executions_;
    cv_.notify_all();
    cv_.wait(lock, [this] {return !hold;});
    return executes && !stopped_;
  }

  void set_velocity_cap(double cap) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    caps_.push_back(cap);
  }

  void set_velocity(double scaling) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    velocities_.push_back(scaling);
  }

  void stop() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stops;
    stopped_ = true;
    hold = false;
    cv_.notify_all();
  }

  void release()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    hold = false;
    cv_.notify_all();
  }

  bool wait_for_execute()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, 5s, [this] {return executions_ > 0;});
  }

  std::vector<Pose> planned()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return planned_;
  }
  std::vector<bool> position_only()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return position_only_;
  }
  double eef_step()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return eef_step_;
  }
  std::vector<double> caps()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return caps_;
  }
  std::vector<double> velocities()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return velocities_;
  }
  int executions()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return executions_;
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<Pose> planned_;
  std::vector<bool> position_only_;
  std::vector<double> caps_;
  std::vector<double> velocities_;
  double eef_step_ = 0.0;
  int executions_ = 0;
  bool stopped_ = false;
};

geometry_msgs::msg::TransformStamped world_to(
  const rclcpp::Time & stamp, const std::string & child, double x, double y, double z)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = stamp;
  t.header.frame_id = "world";
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.translation.z = z;
  t.transform.rotation.w = 1.0;
  return t;
}

geometry_msgs::msg::Pose to_msg(const Pose & p)
{
  geometry_msgs::msg::Pose m;
  m.position.x = p.position.x;
  m.position.y = p.position.y;
  m.position.z = p.position.z;
  m.orientation.x = p.orientation.x;
  m.orientation.y = p.orientation.y;
  m.orientation.z = p.orientation.z;
  m.orientation.w = p.orientation.w;
  return m;
}

MoveToPose::Goal pose_goal(const std::string & frame, const Pose & pose)
{
  MoveToPose::Goal goal;
  goal.target.header.frame_id = frame;
  goal.target.pose = to_msg(pose);
  return goal;
}

// Pick in front of the tcp, place beside it; tcp orientation
PickAndPlace::Goal pick_goal(const std::string & frame, double approach_height = 0.0)
{
  PickAndPlace::Goal goal;
  goal.pick.header.frame_id = frame;
  goal.pick.pose = to_msg({{0.18, -0.08, 0.03}, TCP.orientation});
  goal.place.header.frame_id = frame;
  goal.place.pose = to_msg({{0.18, 0.08, 0.03}, TCP.orientation});
  goal.approach_height_m = approach_height;
  return goal;
}

// A workspace in the test's `table` frame: two spots like pick_goal's poses, one high spot, and
// an object with its own gripper openings and speed cap
std::string workspace_file()
{
  const std::string path = testing::TempDir() + "move_to_pose_workspace.yaml";
  std::ofstream(path) <<
    "frame: table\n"
    "spots:\n"
    "  a: {x: 0.18, y: -0.08, z: 0.03}\n"
    "  b: {x: 0.18, y: 0.08, z: 0.03}\n"
    "  high: {x: 0.20, y: 0.0, z: 0.20}\n"
    "objects:\n"
    "  box: {size_m: [0.02, 0.02, 0.04], grasp_height_m: 0.01, gripper_open: 0.8,\n"
    "        gripper_closed: 0.1, max_velocity_scaling: 0.05}\n";
  return path;
}

PickAndPlace::Goal named_goal(
  const std::string & pick, const std::string & place, const std::string & object)
{
  PickAndPlace::Goal goal;
  goal.pick_spot = pick;
  goal.place_spot = place;
  goal.object = object;
  return goal;
}

MoveCartesian::Goal line_goal(const std::string & frame, double eef_step = 0.0)
{
  MoveCartesian::Goal goal;
  goal.header.frame_id = frame;
  goal.waypoints.push_back(to_msg(TCP));
  goal.eef_step_m = eef_step;
  return goal;
}

class MoveToPoseNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void TearDown() override
  {
    if (fake_) {fake_->release();}
    std::this_thread::sleep_for(100ms);   // a goal thread ends after its result is sent
    if (executor_) {executor_->cancel();}
    if (spinner_.joinable()) {spinner_.join();}
    if (node_) {node_->stop();}   // as main does once the executor has stopped
    helper_.reset();
    node_.reset();
  }

  // The node (fast settle and TF timeout) with a fake MotionGroup, and the test node, spinning.
  // `granted`: how /arm/take_control answers; nothing: no such service.
  void start(
    const std::vector<rclcpp::Parameter> & extra = {}, std::optional<bool> granted = std::nullopt)
  {
    helper_ = std::make_shared<rclcpp::Node>("move_to_pose_test");
    tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
    tf_->sendTransform(
      {world_to(helper_->now(), "tcp", TCP.position.x, TCP.position.y, TCP.position.z),
        world_to(helper_->now(), "table", TABLE_X, 0.0, 0.0)});
    if (granted) {
      control_ = helper_->create_service<TakeControl>(
        "/arm/take_control",
        [this, ok = *granted](
          const TakeControl::Request::SharedPtr request,
          TakeControl::Response::SharedPtr response) {
          std::lock_guard<std::mutex> lock(mutex_);
          control_requests_.push_back(*request);
          response->success = ok || request->release;
          response->owner = ok ? request->source : "web";
          response->message = ok ? "" : "owned by web";
        });
      // The controller manager of the real arm, braco_hardware and arm_controller already active
      list_hardware_ = helper_->create_service<MoveToPoseNode::ListHardware>(
        "/controller_manager/list_hardware_components",
        [](
          const MoveToPoseNode::ListHardware::Request::SharedPtr,
          MoveToPoseNode::ListHardware::Response::SharedPtr response) {
          response->component.resize(1);
          response->component[0].name = "BracoSystem";
          response->component[0].state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
        });
      list_controllers_ = helper_->create_service<MoveToPoseNode::ListControllers>(
        "/controller_manager/list_controllers",
        [](
          const MoveToPoseNode::ListControllers::Request::SharedPtr,
          MoveToPoseNode::ListControllers::Response::SharedPtr response) {
          response->controller.resize(1);
          response->controller[0].name = "arm_controller";
          response->controller[0].state = "active";
        });
    }
    // gripper_action_controller of the Gazebo arm (the node's default gripper:=sim)
    gripper_server_ = rclcpp_action::create_server<GripperCommand>(
      helper_, braco_mission::GripperConfig().action,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperCommand::Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        gripper_positions_.push_back(goal->command.position.at(0));
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>>) {
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>> goal) {
        auto result = std::make_shared<GripperCommand::Result>();
        if (gripper_works_) {
          goal->succeed(result);
        } else {
          goal->abort(result);
        }
      });
    pose_client_ = rclcpp_action::create_client<MoveToPose>(helper_, "move_to_pose");
    line_client_ = rclcpp_action::create_client<MoveCartesian>(helper_, "move_cartesian");
    pick_client_ = rclcpp_action::create_client<PickAndPlace>(helper_, "pick_and_place");

    std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("settle_s", 0.0), rclcpp::Parameter("tf_timeout_s", 0.5)};
    params.insert(params.end(), extra.begin(), extra.end());
    node_ = std::make_shared<MoveToPoseNode>(
      rclcpp::NodeOptions().parameter_overrides(params),
      [this](const rclcpp::Node::SharedPtr &, const MotionConfig & config) {
        config_ = config;
        auto fake = std::make_unique<FakeMotionGroup>();
        fake_ = fake.get();
        return fake;
      });
    node_->start();

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    spinner_ = std::thread([this] {executor_->spin();});
    ASSERT_TRUE(pose_client_->wait_for_action_server(5s));
    ASSERT_TRUE(line_client_->wait_for_action_server(5s));
    ASSERT_TRUE(pick_client_->wait_for_action_server(5s));
    std::this_thread::sleep_for(200ms);   // the node's TF listener gets the static frames
  }

  template<typename Action>
  typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr send(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename Action::Goal & goal)
  {
    auto future = client->async_send_goal(goal);
    if (future.wait_for(5s) != std::future_status::ready) {return nullptr;}
    return future.get();
  }

  template<typename Action>
  typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult result(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename rclcpp_action::ClientGoalHandle<Action>::SharedPtr & handle)
  {
    typename rclcpp_action::ClientGoalHandle<Action>::WrappedResult out{};
    out.code = ResultCode::UNKNOWN;
    out.result = std::make_shared<typename Action::Result>();
    if (!handle) {
      ADD_FAILURE() << "goal rejected";
      return out;
    }
    auto future = client->async_get_result(handle);
    if (future.wait_for(10s) != std::future_status::ready) {
      ADD_FAILURE() << "no result";
      return out;
    }
    return future.get();
  }

  rclcpp_action::ClientGoalHandle<MoveToPose>::WrappedResult move(const MoveToPose::Goal & goal)
  {
    return result<MoveToPose>(pose_client_, send<MoveToPose>(pose_client_, goal));
  }

  // A pick-and-place goal; `stages` gets its feedback
  rclcpp_action::ClientGoalHandle<PickAndPlace>::SharedPtr send_pick(
    const PickAndPlace::Goal & goal)
  {
    rclcpp_action::Client<PickAndPlace>::SendGoalOptions options;
    options.feedback_callback = [this](
      rclcpp_action::ClientGoalHandle<PickAndPlace>::SharedPtr,
      const std::shared_ptr<const PickAndPlace::Feedback> feedback) {
        std::lock_guard<std::mutex> lock(mutex_);
        stages_.push_back(feedback->stage);
      };
    auto future = pick_client_->async_send_goal(goal, options);
    if (future.wait_for(5s) != std::future_status::ready) {return nullptr;}
    return future.get();
  }

  rclcpp_action::ClientGoalHandle<PickAndPlace>::WrappedResult pick(
    const PickAndPlace::Goal & goal)
  {
    return result<PickAndPlace>(pick_client_, send_pick(goal));
  }

  std::vector<std::string> stages()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stages_;
  }

  std::vector<double> gripper_positions()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return gripper_positions_;
  }

  rclcpp_action::ClientGoalHandle<MoveCartesian>::WrappedResult line(
    const MoveCartesian::Goal & goal)
  {
    return result<MoveCartesian>(line_client_, send<MoveCartesian>(line_client_, goal));
  }

  std::vector<TakeControl::Request> control_requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return control_requests_;
  }

  // /arm/stopped as arm_driver publishes it: latched
  void publish_stopped(bool latched)
  {
    if (!stopped_pub_) {
      stopped_pub_ = helper_->create_publisher<std_msgs::msg::Bool>(
        "/arm/stopped", rclcpp::QoS(1).transient_local());
    }
    std_msgs::msg::Bool msg;
    msg.data = latched;
    stopped_pub_->publish(msg);
  }

  FakeMotionGroup * fake_ = nullptr;   // owned by node_
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stopped_pub_;
  std::shared_ptr<MoveToPoseNode> node_;
  rclcpp::Node::SharedPtr helper_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  rclcpp::Service<TakeControl>::SharedPtr control_;
  rclcpp::Service<MoveToPoseNode::ListHardware>::SharedPtr list_hardware_;
  rclcpp::Service<MoveToPoseNode::ListControllers>::SharedPtr list_controllers_;
  rclcpp_action::Client<MoveToPose>::SharedPtr pose_client_;
  rclcpp_action::Client<MoveCartesian>::SharedPtr line_client_;
  rclcpp_action::Client<PickAndPlace>::SharedPtr pick_client_;
  MotionConfig config_;   // what the node gave its motion group
  rclcpp_action::Server<GripperCommand>::SharedPtr gripper_server_;
  std::atomic<bool> gripper_works_{true};
  std::vector<double> gripper_positions_;
  std::vector<std::string> stages_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  std::mutex mutex_;
  std::vector<TakeControl::Request> control_requests_;
};

}  // namespace

// ---- the node ----------------------------------------------------------------------------

TEST_F(MoveToPoseNodeTest, DeclaresTheDefaultParameters)
{
  const auto node = std::make_shared<MoveToPoseNode>();   // MoveIt: not started, not reached
  EXPECT_EQ(node->get_parameter("group").as_string(), "arm");
  EXPECT_EQ(node->get_parameter("end_effector").as_string(), "tcp");
  EXPECT_FALSE(node->get_parameter("use_control").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("velocity_scaling").as_double(), 0.1);
  EXPECT_DOUBLE_EQ(node->get_parameter("max_velocity_scaling").as_double(), 0.7);
  EXPECT_DOUBLE_EQ(node->get_parameter("acceleration_scaling").as_double(), 0.1);
  EXPECT_EQ(node->get_parameter("gripper").as_string(), "sim");
  EXPECT_EQ(node->get_parameter("gripper_joint").as_string(), "gripper_controller");
  EXPECT_DOUBLE_EQ(node->get_parameter("gripper_open_position").as_double(), 0.15);
  EXPECT_DOUBLE_EQ(node->get_parameter("gripper_closed_position").as_double(), -0.74);
}

TEST_F(MoveToPoseNodeTest, KeepsTheElbowUpByDefault)
{
  start();
  EXPECT_EQ(config_.elbow_joint, "joint3");
  EXPECT_NEAR(config_.elbow_max_rad, 20.0 * M_PI / 180.0, 1e-3);
}

TEST_F(MoveToPoseNodeTest, MaxVelocityIsAParameterNeverUnderTheDefault)
{
  start({rclcpp::Parameter("max_velocity_scaling", 0.3)});
  EXPECT_DOUBLE_EQ(config_.max_velocity_scaling, 0.3);
}

TEST_F(MoveToPoseNodeTest, MaxVelocityUnderTheDefaultIsTheDefault)
{
  start({rclcpp::Parameter("max_velocity_scaling", 0.05)});
  EXPECT_DOUBLE_EQ(config_.max_velocity_scaling, 0.1);
}

TEST_F(MoveToPoseNodeTest, ElbowLimitIsAParameter)
{
  start({rclcpp::Parameter("elbow_max_deg", 180.0)});   // past joint3's limit: no constraint
  EXPECT_NEAR(config_.elbow_max_rad, M_PI, 1e-9);
}

TEST_F(MoveToPoseNodeTest, ProgramExitsOnABadParameter)
{
  for (const char * bad : {"settle_s:=oops", "gripper:=magnet",
      "workspace_file:=/nonexistent/workspace.yaml"})
  {
    const std::string command = std::string(MOVE_TO_POSE_EXE) +
      " --ros-args -p " + bad + " > /dev/null 2>&1";
    const int status = std::system(command.c_str());
    ASSERT_TRUE(WIFEXITED(status)) << bad;
    EXPECT_EQ(WEXITSTATUS(status), 1) << bad;
  }
}

// ---- /move_to_pose ---------------------------------------------------------------------

TEST_F(MoveToPoseNodeTest, ReachesAPoseInThePlanningFrame)
{
  start();
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED);
  EXPECT_TRUE(r.result->success);
  EXPECT_TRUE(contains(r.result->message, "reached"));
  EXPECT_NEAR(r.result->position_error_m, 0.0, 1e-9);
  ASSERT_EQ(fake_->planned().size(), 1u);
  EXPECT_FALSE(fake_->position_only().front());
}

TEST_F(MoveToPoseNodeTest, TransformsTheGoalIntoThePlanningFrame)
{
  start();
  Pose in_table = TCP;
  in_table.position.x -= TABLE_X;
  const auto r = move(pose_goal("table", in_table));
  EXPECT_TRUE(r.result->success) << r.result->message;
  ASSERT_EQ(fake_->planned().size(), 1u);
  EXPECT_NEAR(fake_->planned().front().position.x, TCP.position.x, 1e-9);
}

TEST_F(MoveToPoseNodeTest, PositionOnlyGoalStaysPositionOnlyAfterTheTransform)
{
  start();
  Pose in_table{{TCP.position.x - TABLE_X, 0.0, TCP.position.z}, {0.0, 0.0, 0.0, 0.0}};
  const auto r = move(pose_goal("table", in_table));
  EXPECT_TRUE(r.result->success) << r.result->message;
  EXPECT_TRUE(r.result->position_only);
  EXPECT_TRUE(std::isnan(r.result->orientation_error_rad));
  ASSERT_EQ(fake_->position_only().size(), 1u);
  EXPECT_TRUE(fake_->position_only().front());
}

TEST_F(MoveToPoseNodeTest, UnknownFrameIsRefused)
{
  start();
  const auto r = move(pose_goal("nowhere", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "goal refused: no transform from nowhere to world"));
  EXPECT_TRUE(std::isnan(r.result->position_error_m));
  EXPECT_TRUE(fake_->planned().empty());
}

TEST_F(MoveToPoseNodeTest, NoPlanAborts)
{
  start();
  fake_->plans = false;
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "no plan: no plan to the pose"));
  EXPECT_EQ(fake_->executions(), 0);
}

TEST_F(MoveToPoseNodeTest, FailedExecutionAborts)
{
  start();
  fake_->executes = false;
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(
    contains(r.result->message, "execution failed: arm_controller did not complete"));
}

TEST_F(MoveToPoseNodeTest, NoTcpTransformIsAFailure)
{
  start({rclcpp::Parameter("end_effector", "nowhere")});
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "not available from TF"));
}

TEST_F(MoveToPoseNodeTest, CancelStopsTheArm)
{
  start();
  fake_->hold = true;
  const auto handle = send<MoveToPose>(pose_client_, pose_goal("", TCP));
  ASSERT_TRUE(handle);
  ASSERT_TRUE(fake_->wait_for_execute());
  auto cancel = pose_client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(5s), std::future_status::ready);
  const auto r = result<MoveToPose>(pose_client_, handle);
  EXPECT_EQ(r.code, ResultCode::CANCELED);
  EXPECT_FALSE(r.result->success);
  EXPECT_EQ(r.result->message.rfind("cancelled: ", 0), 0u);
  EXPECT_EQ(fake_->stops, 1);
}

TEST_F(MoveToPoseNodeTest, StopLatchedDuringAGoalStopsTheArm)
{
  start({rclcpp::Parameter("use_control", true)}, true);
  publish_stopped(false);
  fake_->hold = true;
  const auto handle = send<MoveCartesian>(line_client_, line_goal(""));
  ASSERT_TRUE(handle);
  ASSERT_TRUE(fake_->wait_for_execute());
  publish_stopped(true);
  const auto r = result<MoveCartesian>(line_client_, handle);
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_EQ(r.result->message.rfind("STOP latched in arm_driver: ", 0), 0u) << r.result->message;
  EXPECT_EQ(fake_->stops, 1);
}

TEST_F(MoveToPoseNodeTest, StopWithoutAGoalStopsNothing)
{
  start({rclcpp::Parameter("use_control", true)}, true);
  publish_stopped(true);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake_->stops, 0);
}

TEST_F(MoveToPoseNodeTest, SimulationIgnoresTheStopTopic)
{
  start();
  fake_->hold = true;
  const auto handle = send<MoveToPose>(pose_client_, pose_goal("", TCP));
  ASSERT_TRUE(handle);
  ASSERT_TRUE(fake_->wait_for_execute());
  publish_stopped(true);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake_->stops, 0);
  fake_->release();
  EXPECT_EQ(result<MoveToPose>(pose_client_, handle).code, ResultCode::SUCCEEDED);
}

TEST_F(MoveToPoseNodeTest, OneGoalAtATimeOnEitherAction)
{
  start();
  fake_->hold = true;
  const auto first = send<MoveToPose>(pose_client_, pose_goal("", TCP));
  ASSERT_TRUE(first);
  ASSERT_TRUE(fake_->wait_for_execute());
  EXPECT_FALSE(send<MoveToPose>(pose_client_, pose_goal("", TCP)));
  EXPECT_FALSE(send<MoveCartesian>(line_client_, line_goal("")));
  fake_->release();
  EXPECT_EQ(result<MoveToPose>(pose_client_, first).code, ResultCode::SUCCEEDED);
}

// ---- /arm/take_control (use_control: the real arm) -------------------------------------

TEST_F(MoveToPoseNodeTest, RealArmTakesAndReleasesTheControl)
{
  start({rclcpp::Parameter("use_control", true)}, true);
  const auto r = move(pose_goal("", TCP));
  EXPECT_TRUE(r.result->success) << r.result->message;
  const auto calls = control_requests();
  ASSERT_EQ(calls.size(), 2u);
  EXPECT_EQ(calls[0].source, "mission");
  EXPECT_FALSE(calls[0].force);
  EXPECT_FALSE(calls[0].release);
  EXPECT_TRUE(calls[1].release);
}

TEST_F(MoveToPoseNodeTest, RefusedControlSaysWhoOwnsIt)
{
  start({rclcpp::Parameter("use_control", true)}, false);
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "control refused: owned by web (owner: web)"));
  EXPECT_TRUE(fake_->planned().empty());
}

TEST_F(MoveToPoseNodeTest, NoControlServiceIsARefusal)
{
  start({rclcpp::Parameter("use_control", true)});
  const auto r = move(pose_goal("", TCP));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "/arm/take_control did not answer"));
}

// ---- /move_cartesian -------------------------------------------------------------------

TEST_F(MoveToPoseNodeTest, LineReachesTheWaypointWithTheDefaultStep)
{
  start();
  const auto r = line(line_goal(""));
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  EXPECT_DOUBLE_EQ(r.result->fraction, 1.0);
  EXPECT_DOUBLE_EQ(fake_->eef_step(), 0.005);   // eef_step_m 0: the node's eef_step_m
}

TEST_F(MoveToPoseNodeTest, PoseGoalRunsAtItsOwnSpeedThenTheNodes)
{
  start();
  MoveToPose::Goal goal = pose_goal("", TCP);
  goal.velocity_scaling = 0.3;
  const auto r = move(goal);
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  EXPECT_EQ(fake_->velocities(), (std::vector<double>{0.3, 0.0}));
}

TEST_F(MoveToPoseNodeTest, LineGoalRunsAtItsOwnSpeedThenTheNodes)
{
  start();
  MoveCartesian::Goal goal = line_goal("");
  goal.velocity_scaling = 0.05;
  const auto r = line(goal);
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  EXPECT_EQ(fake_->velocities(), (std::vector<double>{0.05, 0.0}));
}

TEST_F(MoveToPoseNodeTest, GoalSpeedOutOfRangeIsRefusedBeforeMoving)
{
  start();
  MoveToPose::Goal pose = pose_goal("", TCP);
  pose.velocity_scaling = 1.5;
  const auto p = move(pose);
  EXPECT_EQ(p.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(p.result->message, "velocity_scaling")) << p.result->message;
  MoveCartesian::Goal straight = line_goal("");
  straight.velocity_scaling = -0.1;
  const auto l = line(straight);
  EXPECT_EQ(l.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(l.result->message, "velocity_scaling")) << l.result->message;
  EXPECT_TRUE(fake_->planned().empty());
  EXPECT_TRUE(fake_->velocities().empty());
}

TEST_F(MoveToPoseNodeTest, LineUsesTheGoalStep)
{
  start();
  line(line_goal("", 0.01));
  EXPECT_DOUBLE_EQ(fake_->eef_step(), 0.01);
}

TEST_F(MoveToPoseNodeTest, PartialLineIsNotExecuted)
{
  start();
  fake_->fraction = 0.5;
  const auto r = line(line_goal(""));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "(minimum 100.0%)"));   // min_fraction 0: 1.0
  EXPECT_EQ(fake_->executions(), 0);
}

TEST_F(MoveToPoseNodeTest, LinePlanningErrorAborts)
{
  start();
  fake_->fraction = -1.0;
  const auto r = line(line_goal(""));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_DOUBLE_EQ(r.result->fraction, -1.0);
  EXPECT_TRUE(contains(r.result->message, "no Cartesian path: TOTG failed"));
}

TEST_F(MoveToPoseNodeTest, LineInAnUnknownFrameIsRefused)
{
  start();
  const auto r = line(line_goal("nowhere"));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_TRUE(contains(r.result->message, "goal refused: no transform"));
  EXPECT_TRUE(std::isnan(r.result->fraction));
  EXPECT_TRUE(fake_->planned().empty());
}

// ---- /pick_and_place -------------------------------------------------------------------

// The fake arm never moves (the tcp stays where TF says): wide tolerances let every stage
// succeed, and the errors reported are the distances from that tcp.
const std::vector<rclcpp::Parameter> WIDE = {
  rclcpp::Parameter("position_tolerance_m", 10.0),
  rclcpp::Parameter("orientation_tolerance_deg", 180.0)};

TEST_F(MoveToPoseNodeTest, PickAndPlaceStagesAreTheActionConstants)
{
  EXPECT_EQ(stage::GOAL, PickAndPlace::Feedback::STAGE_GOAL);
  EXPECT_EQ(stage::CONTROL, PickAndPlace::Feedback::STAGE_CONTROL);
  EXPECT_EQ(stage::OPEN, PickAndPlace::Feedback::STAGE_OPEN);
  EXPECT_EQ(stage::PRE_GRASP, PickAndPlace::Feedback::STAGE_PRE_GRASP);
  EXPECT_EQ(stage::APPROACH_PICK, PickAndPlace::Feedback::STAGE_APPROACH_PICK);
  EXPECT_EQ(stage::CLOSE, PickAndPlace::Feedback::STAGE_CLOSE);
  EXPECT_EQ(stage::GRASP_CHECK, PickAndPlace::Feedback::STAGE_GRASP_CHECK);
  EXPECT_EQ(stage::RETREAT_PICK, PickAndPlace::Feedback::STAGE_RETREAT_PICK);
  EXPECT_EQ(stage::PRE_PLACE, PickAndPlace::Feedback::STAGE_PRE_PLACE);
  EXPECT_EQ(stage::APPROACH_PLACE, PickAndPlace::Feedback::STAGE_APPROACH_PLACE);
  EXPECT_EQ(stage::RELEASE, PickAndPlace::Feedback::STAGE_RELEASE);
  EXPECT_EQ(stage::RETREAT_PLACE, PickAndPlace::Feedback::STAGE_RETREAT_PLACE);
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceRunsEveryStage)
{
  start(WIDE);
  const auto r = pick(pick_goal(""));
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  EXPECT_TRUE(r.result->success);
  EXPECT_EQ(r.result->failed_stage, "");
  // Every stage, in order. A feedback sent before the client has the goal handle is lost
  // (rclcpp): the first stage may be missing, the gripper calls below show it ran.
  const std::vector<std::string> all = {
    stage::OPEN, stage::PRE_GRASP, stage::APPROACH_PICK, stage::CLOSE, stage::GRASP_CHECK,
    stage::RETREAT_PICK, stage::PRE_PLACE, stage::APPROACH_PLACE, stage::RELEASE,
    stage::RETREAT_PLACE};
  const auto got = stages();
  ASSERT_GE(got.size(), all.size() - 1);
  EXPECT_TRUE(std::equal(got.begin(), got.end(), all.end() - got.size()));
  // open, close, open with the default positions of the Gazebo gripper
  EXPECT_EQ(gripper_positions(), (std::vector<double>{0.15, -0.74, 0.15}));
  // The fake controller says nothing of the joint: the grasp could not be checked
  EXPECT_FALSE(r.result->grasp_checked);
  EXPECT_TRUE(contains(r.result->message, "grasp not checked")) << r.result->message;
  EXPECT_EQ(fake_->executions(), 6);
  // The errors are measured from TF: the fake tcp did not move
  const double pick_error = std::hypot(0.18 - TCP.position.x, -0.08, 0.03 - TCP.position.z);
  EXPECT_NEAR(r.result->pick_position_error_m, pick_error, 1e-6);
  EXPECT_NEAR(r.result->place_position_error_m, pick_error, 1e-6);   // mirrored in y
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceUsesTheDefaultApproachHeight)
{
  start({WIDE[0], WIDE[1], rclcpp::Parameter("approach_height_m", 0.07)});
  pick(pick_goal(""));
  const auto planned = fake_->planned();
  ASSERT_FALSE(planned.empty());
  EXPECT_NEAR(planned[0].position.z, 0.03 + 0.07, 1e-9);   // the pre-grasp
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceTransformsBothPoses)
{
  start(WIDE);
  pick(pick_goal("table", 0.05));
  const auto planned = fake_->planned();
  ASSERT_FALSE(planned.empty());
  EXPECT_NEAR(planned[0].position.x, TABLE_X + 0.18, 1e-9);
}

// ---- /pick_and_place by name -------------------------------------------------------------

TEST_F(MoveToPoseNodeTest, PickAndPlaceBySpotAndObjectNames)
{
  start({WIDE[0], WIDE[1], rclcpp::Parameter("workspace_file", workspace_file())});
  const auto r = pick(named_goal("a", "b", "box"));
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  const auto planned = fake_->planned();
  ASSERT_FALSE(planned.empty());
  // The pre-grasp: spot a in `table`, raised by the grasp height and the default approach
  EXPECT_NEAR(planned[0].position.x, TABLE_X + 0.18, 1e-9);
  EXPECT_NEAR(planned[0].position.y, -0.08, 1e-9);
  EXPECT_NEAR(planned[0].position.z, 0.03 + 0.01 + 0.05, 1e-9);
  // The object's openings on the Gazebo joint: open 0.8, close 0.1, release 0.8
  const auto g = gripper_positions();
  ASSERT_EQ(g.size(), 3u);
  EXPECT_NEAR(g[0], 0.8 * 0.15 + 0.2 * -0.74, 1e-9);
  EXPECT_NEAR(g[1], 0.1 * 0.15 + 0.9 * -0.74, 1e-9);
  EXPECT_NEAR(g[2], g[0], 1e-9);
  // Its speed cap for this goal only
  EXPECT_EQ(fake_->caps(), (std::vector<double>{0.05, 1.0}));
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceMixesASpotAndAPose)
{
  start({WIDE[0], WIDE[1], rclcpp::Parameter("workspace_file", workspace_file())});
  PickAndPlace::Goal goal = pick_goal("");
  goal.pick = geometry_msgs::msg::PoseStamped();
  goal.pick_spot = "a";
  const auto r = pick(goal);
  EXPECT_EQ(r.code, ResultCode::SUCCEEDED) << r.result->message;
  // No object: the default openings and no cap
  EXPECT_EQ(gripper_positions(), (std::vector<double>{0.15, -0.74, 0.15}));
  EXPECT_EQ(fake_->caps(), (std::vector<double>{1.0, 1.0}));
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceRefusesBadNamesBeforeMoving)
{
  start({WIDE[0], WIDE[1], rclcpp::Parameter("workspace_file", workspace_file())});
  struct Case
  {
    PickAndPlace::Goal goal;
    const char * why;
  };
  PickAndPlace::Goal both = named_goal("a", "b", "");
  both.place.header.frame_id = "world";
  PickAndPlace::Goal too_high = named_goal("high", "b", "");
  too_high.approach_height_m = 0.1;
  const std::vector<Case> cases = {
    {named_goal("a9", "b", ""), "goal refused: pick: unknown spot 'a9' (known: a, b, high)"},
    {named_goal("a", "b9", ""), "goal refused: place: unknown spot 'b9'"},
    {named_goal("a", "b", "ball"), "goal refused: unknown object 'ball' (known: box)"},
    {both, "goal refused: place: both a spot and a pose given, set one"},
    {too_high, "goal refused: pick: spot 'high': too high"},
  };
  for (const Case & c : cases) {
    const auto r = pick(c.goal);
    EXPECT_EQ(r.code, ResultCode::ABORTED) << c.why;
    EXPECT_EQ(r.result->failed_stage, stage::GOAL) << c.why;
    EXPECT_TRUE(contains(r.result->message, c.why)) << r.result->message;
  }
  // Nothing moved, the gripper neither
  EXPECT_TRUE(fake_->planned().empty());
  EXPECT_TRUE(gripper_positions().empty());
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceByNameWithoutWorkspaceIsRefused)
{
  start(WIDE);
  PickAndPlace::Goal poses_and_object = pick_goal("");
  poses_and_object.object = "box";
  for (const auto & goal : {named_goal("a", "b", ""), poses_and_object}) {
    const auto r = pick(goal);
    EXPECT_EQ(r.result->failed_stage, stage::GOAL);
    EXPECT_TRUE(contains(r.result->message, "no workspace_file loaded")) << r.result->message;
  }
  EXPECT_TRUE(fake_->planned().empty());
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceInAnUnknownFrameMovesNothing)
{
  start(WIDE);
  const auto r = pick(pick_goal("nowhere"));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_EQ(r.result->failed_stage, stage::GOAL);
  EXPECT_TRUE(contains(r.result->message, "no transform from nowhere")) << r.result->message;
  EXPECT_TRUE(std::isnan(r.result->pick_position_error_m));
  EXPECT_TRUE(gripper_positions().empty());
  EXPECT_TRUE(fake_->planned().empty());
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceGripperFailureStopsIt)
{
  start(WIDE);
  gripper_works_ = false;
  const auto r = pick(pick_goal(""));
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_EQ(r.result->failed_stage, stage::OPEN);
  EXPECT_EQ(r.result->message, "open: open gripper: aborted by gripper_action_controller");
  EXPECT_TRUE(fake_->planned().empty());
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceCancelStopsTheArmAtTheStage)
{
  start(WIDE);
  fake_->hold = true;
  const auto handle = send_pick(pick_goal(""));
  ASSERT_TRUE(handle);
  ASSERT_TRUE(fake_->wait_for_execute());   // the pre-grasp
  auto cancel = pick_client_->async_cancel_goal(handle);
  ASSERT_EQ(cancel.wait_for(5s), std::future_status::ready);
  const auto r = result<PickAndPlace>(pick_client_, handle);
  EXPECT_EQ(r.code, ResultCode::CANCELED);
  EXPECT_EQ(r.result->failed_stage, stage::PRE_GRASP);
  EXPECT_EQ(r.result->message.rfind("pre_grasp: cancelled (", 0), 0u) << r.result->message;
  EXPECT_EQ(fake_->stops, 1);
  EXPECT_EQ(fake_->executions(), 1);
  EXPECT_EQ(gripper_positions().size(), 1u);   // opened, never closed
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceStopHoldsTheControlThenReleasesIt)
{
  start({WIDE[0], WIDE[1], rclcpp::Parameter("use_control", true)}, true);
  publish_stopped(false);
  fake_->hold = true;
  const auto handle = send_pick(pick_goal(""));
  ASSERT_TRUE(handle);
  ASSERT_TRUE(fake_->wait_for_execute());
  publish_stopped(true);
  const auto r = result<PickAndPlace>(pick_client_, handle);
  EXPECT_EQ(r.code, ResultCode::ABORTED);
  EXPECT_EQ(r.result->failed_stage, stage::PRE_GRASP);
  EXPECT_EQ(r.result->message.rfind("pre_grasp: STOP latched in arm_driver (", 0), 0u)
    << r.result->message;
  const auto calls = control_requests();   // taken once, released once
  ASSERT_EQ(calls.size(), 2u);
  EXPECT_FALSE(calls[0].release);
  EXPECT_TRUE(calls[1].release);
}

TEST_F(MoveToPoseNodeTest, PickAndPlaceIsOneGoalAtATimeToo)
{
  start(WIDE);
  fake_->hold = true;
  const auto first = send<MoveToPose>(pose_client_, pose_goal("", TCP));
  ASSERT_TRUE(first);
  ASSERT_TRUE(fake_->wait_for_execute());
  EXPECT_FALSE(send_pick(pick_goal("")));
  fake_->release();
  EXPECT_EQ(result<MoveToPose>(pose_client_, first).code, ResultCode::SUCCEEDED);
}
