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

// ArmDriver against PtyArm (mycobot_cpp/test/pty_arm.hpp): the node opens the pseudo-terminal as
// its port, a client node in the same executor uses its topics and services, and the frames the
// fake arm received show what reached the serial port.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "braco_driver/arm_driver.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pty_arm.hpp"

using namespace std::chrono_literals;
using braco_interfaces::msg::ArmCommand;
using braco_interfaces::msg::JointTarget;
using braco_interfaces::msg::ServoTemperatures;
using braco_interfaces::msg::ServoVoltages;
using braco_interfaces::srv::GetGripper;
using braco_interfaces::msg::ReleasedJoints;
using braco_interfaces::srv::ReleaseJoint;
using braco_interfaces::srv::TakeControl;
using lifecycle_msgs::msg::State;
using mycobot::fake::PtyArm;
using std_srvs::srv::SetBool;
using std_srvs::srv::Trigger;
namespace protocol = mycobot::protocol;

namespace
{

constexpr double DEG_TO_RAD = M_PI / 180.0;

// Poll `done` until it holds or `timeout` expires.
bool waitUntil(const std::function<bool()> & done, std::chrono::milliseconds timeout = 3s)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (done()) {return true;}
    std::this_thread::sleep_for(10ms);
  }
  return done();
}

class ArmDriverTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    arm_ = std::make_unique<PtyArm>();
    arm_->serve();
  }

  void TearDown() override
  {
    stopHeartbeats();
    if (executor_) {executor_->cancel();}
    if (spinner_.joinable()) {spinner_.join();}
    client_.reset();
    driver_.reset();   // its destructor sends the final stop, so before the fake arm goes
    arm_.reset();
  }

  // The driver on the fake arm's port (temperatures every 0.2 s), and the client node, both
  // spinning in one thread. There is no Pi here: the heartbeat check is off unless a test sets
  // heartbeat_timeout_ms, else every move by web or mission would latch a STOP.
  void start(const std::vector<rclcpp::Parameter> & extra = {})
  {
    std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("port", arm_->path()),
      rclcpp::Parameter("temp_period_s", 0.2)};
    const bool sets_heartbeat = std::any_of(
      extra.begin(), extra.end(),
      [](const rclcpp::Parameter & p) {return p.get_name() == "heartbeat_timeout_ms";});
    if (!sets_heartbeat) {
      params.emplace_back("heartbeat_timeout_ms", 0);
    }
    params.insert(params.end(), extra.begin(), extra.end());
    driver_ = std::make_shared<braco_driver::ArmDriver>(
      rclcpp::NodeOptions().parameter_overrides(params));
    ASSERT_EQ(driver_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(driver_->activate().id(), State::PRIMARY_STATE_ACTIVE);

    client_ = std::make_shared<rclcpp::Node>("arm_driver_test_client");
    const auto latched = rclcpp::QoS(1).transient_local();
    command_pub_ = client_->create_publisher<ArmCommand>("arm/command", 10);
    led_pub_ = client_->create_publisher<std_msgs::msg::ColorRGBA>("arm/led", 10);
    heartbeat_pub_ = client_->create_publisher<std_msgs::msg::Empty>("arm/heartbeat", 1);
    joint_sub_ = client_->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        joints_.push_back(msg);
      });
    temp_sub_ = client_->create_subscription<ServoTemperatures>(
      "arm/servo_temperatures", 10, [this](const ServoTemperatures & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        temps_.push_back(msg);
      });
    volt_sub_ = client_->create_subscription<ServoVoltages>(
      "arm/servo_voltages", 10, [this](const ServoVoltages & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        volts_.push_back(msg);
      });
    owner_sub_ = client_->create_subscription<std_msgs::msg::String>(
      "arm/control_owner", latched, [this](const std_msgs::msg::String & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        owners_.push_back(msg.data);
      });
    read_only_sub_ = client_->create_subscription<std_msgs::msg::Bool>(
      "arm/read_only", latched, [this](const std_msgs::msg::Bool & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        read_only_.push_back(msg.data);
      });
    stopped_sub_ = client_->create_subscription<std_msgs::msg::Bool>(
      "arm/stopped", latched, [this](const std_msgs::msg::Bool & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        stopped_.push_back(msg.data);
      });
    released_sub_ = client_->create_subscription<ReleasedJoints>(
      "arm/released_joints", latched, [this](const ReleasedJoints & msg) {
        std::string free;
        for (size_t i = 0; i < msg.released.size(); ++i) {
          if (msg.released[i]) {free += std::to_string(i + 1);}
        }
        std::lock_guard<std::mutex> lock(mutex_);
        released_.push_back(free);
      });
    release_joint_client_ = client_->create_client<ReleaseJoint>("arm/release_joint");
    release_stop_client_ = client_->create_client<Trigger>("arm/release_stop");
    take_client_ = client_->create_client<TakeControl>("arm/take_control");
    power_client_ = client_->create_client<Trigger>("arm/power_on");
    release_client_ = client_->create_client<Trigger>("arm/release_servos");
    gripper_client_ = client_->create_client<SetBool>("arm/set_gripper");
    get_gripper_client_ = client_->create_client<GetGripper>("arm/get_gripper");
    rest_client_ = client_->create_client<SetBool>("arm/set_read_only");

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(driver_->get_node_base_interface());
    executor_->add_node(client_);
    spinner_ = std::thread([this] {executor_->spin();});
    // A message published before the subscription is matched would be lost
    ASSERT_TRUE(waitUntil([this] {return command_pub_->get_subscription_count() > 0;}));
    ASSERT_TRUE(waitUntil([this] {return led_pub_->get_subscription_count() > 0;}));
    ASSERT_TRUE(waitUntil([this] {return heartbeat_pub_->get_subscription_count() > 0;}));
  }

  // arm/heartbeat every 50 ms from a thread of its own, as link_heartbeat on the Pi, until
  // stopHeartbeats(): the cable pulled
  void startHeartbeats()
  {
    beating_ = true;
    beat_thread_ = std::thread([this] {
          while (beating_) {
            heartbeat_pub_->publish(std_msgs::msg::Empty());
            std::this_thread::sleep_for(50ms);
          }
        });
  }

  void stopHeartbeats()
  {
    beating_ = false;
    if (beat_thread_.joinable()) {beat_thread_.join();}
  }

  template<typename Srv>
  typename Srv::Response::SharedPtr call(
    const typename rclcpp::Client<Srv>::SharedPtr & client,
    typename Srv::Request::SharedPtr request)
  {
    if (!client->wait_for_service(5s)) {return nullptr;}
    auto future = client->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {return nullptr;}
    return future.get();
  }

  TakeControl::Response::SharedPtr take(
    const std::string & source, bool force = false, bool release = false)
  {
    auto req = std::make_shared<TakeControl::Request>();
    req->source = source;
    req->force = force;
    req->release = release;
    return call<TakeControl>(take_client_, req);
  }

  Trigger::Response::SharedPtr trigger(const rclcpp::Client<Trigger>::SharedPtr & client)
  {
    return call<Trigger>(client, std::make_shared<Trigger::Request>());
  }

  SetBool::Response::SharedPtr setBool(const rclcpp::Client<SetBool>::SharedPtr & client, bool on)
  {
    auto req = std::make_shared<SetBool::Request>();
    req->data = on;
    return call<SetBool>(client, req);
  }

  GetGripper::Response::SharedPtr getGripper()
  {
    return call<GetGripper>(get_gripper_client_, std::make_shared<GetGripper::Request>());
  }

  ReleaseJoint::Response::SharedPtr releaseJoint(int joint, bool release = true)
  {
    auto req = std::make_shared<ReleaseJoint::Request>();
    req->joint = static_cast<uint8_t>(joint);
    req->release = release;
    return call<ReleaseJoint>(release_joint_client_, req);
  }

  void sendJoints(const std::string & source, const std::vector<JointTarget> & targets)
  {
    ArmCommand msg;
    msg.type = ArmCommand::JOINTS;
    msg.targets = targets;
    msg.source = source;
    command_pub_->publish(msg);
  }

  void sendAll(const std::string & source, const std::array<double, 6> & angles, uint8_t speed = 30)
  {
    ArmCommand msg;
    msg.type = ArmCommand::ALL_ANGLES;
    std::copy(angles.begin(), angles.end(), msg.angles_deg.begin());
    msg.speed = speed;
    msg.source = source;
    command_pub_->publish(msg);
  }

  void sendType(const std::string & source, uint8_t type)
  {
    ArmCommand msg;
    msg.type = type;
    msg.source = source;
    command_pub_->publish(msg);
  }

  static JointTarget target(uint8_t joint, double angle_deg, uint8_t speed = 30)
  {
    JointTarget t;
    t.joint = joint;
    t.angle_deg = angle_deg;
    t.speed = speed;
    return t;
  }

  size_t frames(uint8_t cmd) const {return arm_->received(cmd).size();}

  // Descriptors of this process open on the fake arm's port (PtyArm's own included)
  size_t portOpenCount() const
  {
    size_t n = 0;
    for (const auto & fd : std::filesystem::directory_iterator("/proc/self/fd")) {
      std::error_code ec;
      if (std::filesystem::read_symlink(fd.path(), ec) == arm_->path()) {++n;}
    }
    return n;
  }

  std::string lastOwner()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return owners_.empty() ? "?" : owners_.back();
  }

  // The free joints in the last /arm/released_joints, e.g. "46"; "?" none yet
  std::string lastReleased()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return released_.empty() ? "?" : released_.back();
  }
  bool waitReleased(const std::string & joints)
  {
    return waitUntil([&] {return lastReleased() == joints;});
  }

  // Last /arm/stopped value: -1 none yet, 0 false, 1 true
  int lastStopped()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopped_.empty() ? -1 : static_cast<int>(stopped_.back());
  }

  std::unique_ptr<PtyArm> arm_;
  std::shared_ptr<braco_driver::ArmDriver> driver_;
  std::shared_ptr<rclcpp::Node> client_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spinner_;
  std::atomic<bool> beating_{false};
  std::thread beat_thread_;

  std::mutex mutex_;
  std::vector<sensor_msgs::msg::JointState> joints_;
  std::vector<ServoTemperatures> temps_;
  std::vector<ServoVoltages> volts_;
  std::vector<std::string> owners_;
  std::vector<bool> read_only_;
  std::vector<bool> stopped_;
  std::vector<std::string> released_;

  rclcpp::Publisher<ArmCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::ColorRGBA>::SharedPtr led_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<ServoTemperatures>::SharedPtr temp_sub_;
  rclcpp::Subscription<ServoVoltages>::SharedPtr volt_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr owner_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr read_only_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stopped_sub_;
  rclcpp::Subscription<ReleasedJoints>::SharedPtr released_sub_;
  rclcpp::Client<ReleaseJoint>::SharedPtr release_joint_client_;
  rclcpp::Client<Trigger>::SharedPtr release_stop_client_;
  rclcpp::Client<TakeControl>::SharedPtr take_client_;
  rclcpp::Client<Trigger>::SharedPtr power_client_;
  rclcpp::Client<Trigger>::SharedPtr release_client_;
  rclcpp::Client<SetBool>::SharedPtr gripper_client_;
  rclcpp::Client<GetGripper>::SharedPtr get_gripper_client_;
  rclcpp::Client<SetBool>::SharedPtr rest_client_;
};

}  // namespace

// ---- Start and feedback -----------------------------------------------------------

TEST_F(ArmDriverTest, ConfigureFailsOnMissingPort)
{
  auto driver = std::make_shared<braco_driver::ArmDriver>(
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("port", "/dev/does-not-exist")}));
  EXPECT_EQ(driver->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(ArmDriverTest, PublishesAnglesTemperaturesAndVoltages)
{
  arm_->update(
    [](auto & s) {
      s.angles = {10, -20, 30, -40, 50, -60};
      s.temps = {31, 32, 33, 34, 35, 36};
      s.decivolts = {120, 121, 122, 123, 124, 125};
    });
  start();
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !joints_.empty() && temps_.size() >= 2 && !volts_.empty();
      }));
  std::lock_guard<std::mutex> lock(mutex_);
  const auto & j = joints_.back();
  ASSERT_EQ(j.name.size(), 6u);
  EXPECT_EQ(j.name[0], "joint1");
  EXPECT_EQ(j.name[5], "joint6");
  ASSERT_EQ(j.position.size(), 6u);
  EXPECT_NEAR(j.position[0], 10 * DEG_TO_RAD, 1e-6);
  EXPECT_NEAR(j.position[5], -60 * DEG_TO_RAD, 1e-6);
  EXPECT_TRUE(temps_.back().valid);
  EXPECT_EQ(temps_.back().celsius[0], 31);
  EXPECT_EQ(temps_.back().celsius[5], 36);
  EXPECT_TRUE(volts_.back().valid);
  EXPECT_NEAR(volts_.back().volts[0], 12.0, 1e-3);
  EXPECT_NEAR(volts_.back().volts[5], 12.5, 1e-3);
}

TEST_F(ArmDriverTest, SilentArmPublishesInvalidReadingsAndNoAngles)
{
  arm_->update([](auto & s) {s.silent = true;});
  start();
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !temps_.empty() && !volts_.empty();
      }, 10s));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_FALSE(temps_.back().valid);
  EXPECT_FALSE(volts_.back().valid);
  EXPECT_TRUE(joints_.empty());
}

TEST_F(ArmDriverTest, ImplausibleTemperaturesAreInvalidButTheLinkStaysUp)
{
  arm_->update([](auto & s) {s.temps = {35, 35, 35, 35, 35, 200};});   // a corrupted byte
  start();
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return temps_.size() >= 2 && volts_.size() >= 2;
      }));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & t : temps_) {
      EXPECT_FALSE(t.valid);
      EXPECT_EQ(t.celsius[5], 0);   // nothing of the bad reading is published
    }
    // A reply came: the link is up, so the voltage reads after it still go to the arm
    for (const auto & v : volts_) {
      EXPECT_TRUE(v.valid);
    }
    temps_.clear();
  }
  arm_->update([](auto & s) {s.temps[5] = 36;});
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !temps_.empty() && temps_.back().valid;
      }));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(temps_.back().celsius[5], 36);
}

// ---- Control owner ----------------------------------------------------------------

TEST_F(ArmDriverTest, TakeControlRules)
{
  start();
  ASSERT_TRUE(waitUntil([this] {return lastOwner() == "";}));

  auto r = take("web");
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->owner, "web");
  EXPECT_EQ(r->message, "control taken");
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "web";}));

  r = take("web");   // already ours
  EXPECT_TRUE(r->success);

  r = take("joystick");
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->owner, "web");
  EXPECT_EQ(r->message, "the arm is controlled by web");

  r = take("");
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->message, "source must not be empty");

  r = take("joystick", false, true);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->message, "only the owner (web) can release the control");

  const size_t stops = frames(protocol::STOP);
  r = take("joystick", true);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->owner, "joystick");
  EXPECT_EQ(r->message, "control taken from web");
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "joystick";}));
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));   // the arm stopped

  r = take("joystick", false, true);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->owner, "");
  EXPECT_EQ(r->message, "control released");
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));

  r = take("web", false, true);   // releasing a free control is fine
  EXPECT_TRUE(r->success);
}

TEST_F(ArmDriverTest, IdleControlIsFreed)
{
  start({rclcpp::Parameter("control_idle_s", 0.3)});
  ASSERT_TRUE(take("web")->success);
  ASSERT_TRUE(waitUntil([this] {return lastOwner() == "web";}));
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));
}

// ---- Motion -----------------------------------------------------------------------

TEST_F(ArmDriverTest, MotionOnlyFromTheOwner)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  ASSERT_TRUE(take("web")->success);

  sendJoints("joystick", {target(1, 12.5)});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);

  sendJoints("web", {target(7, 10), target(2, 12.5, 40), target(3, -5)});   // 7 is not a joint
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) >= 2;}));
  std::this_thread::sleep_for(200ms);
  const auto sent = arm_->received(protocol::SEND_ANGLE);
  ASSERT_EQ(sent.size(), 2u);
  EXPECT_EQ(sent[0].data[0], 2);
  EXPECT_EQ(mycobot::fake::readInt16(sent[0].data, 1), 1250);
  EXPECT_EQ(sent[0].data[3], 40);
  EXPECT_EQ(sent[1].data[0], 3);
  EXPECT_EQ(mycobot::fake::readInt16(sent[1].data, 1), -500);

  ArmCommand all;
  all.type = ArmCommand::ALL_ANGLES;
  all.angles_deg = {20, 0, 0, 0, 0, 0};
  all.speed = 25;
  all.source = "web";
  command_pub_->publish(all);
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLES) == 1;}));
  // The fake arm moved there, and /joint_states follows
  EXPECT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !joints_.empty() && std::abs(joints_.back().position[0] - 20 * DEG_TO_RAD) < 1e-6;
      }));

  sendType("web", 9);   // unknown type: nothing is sent
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 2u);
  EXPECT_EQ(frames(protocol::SEND_ANGLES), 1u);

  const size_t stops = frames(protocol::STOP);
  sendType("joystick", ArmCommand::STOP);   // STOP passes, whoever sends it
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
}

// command_gap_ms is the pause after each serial command: with three joints pending, one frame
// goes out per gap (round robin), not all three at once.
TEST_F(ArmDriverTest, CommandGapPacesTheSerialCommands)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000), rclcpp::Parameter("command_gap_ms", 400)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5), target(2, 5), target(3, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) >= 1;}));
  std::this_thread::sleep_for(250ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u) << "the next joint did not wait for the gap";
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 3;}));
}

// With a 10 s state period, each motion command is still followed by an angle read.
TEST_F(ArmDriverTest, AnglesAreReadAfterEveryCommand)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000), rclcpp::Parameter("command_gap_ms", 50),
      rclcpp::Parameter("state_rate_hz", 0.1)});
  ASSERT_TRUE(take("web")->success);
  std::this_thread::sleep_for(300ms);   // the first read, at start, is done
  const size_t reads = frames(protocol::GET_ANGLES);
  sendJoints("web", {target(1, 5), target(2, 5), target(3, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 3;}));
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::GET_ANGLES) >= reads + 3;}))
    << "a command was not followed by an angle read";
}

// An angle read with no reply is skipped after a short timeout: the next command still goes out
// fast, the loop does not stall for the default reply timeout.
TEST_F(ArmDriverTest, LostReadDoesNotStallTheLoop)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  ASSERT_TRUE(take("web")->success);
  arm_->update([](auto & s) {s.silent = true;});
  auto all_angles = [this](double j1) {
      ArmCommand all;
      all.type = ArmCommand::ALL_ANGLES;
      all.angles_deg = {j1, 0, 0, 0, 0, 0};
      all.speed = 25;
      all.source = "web";
      command_pub_->publish(all);
    };
  all_angles(10);
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLES) == 1;}));
  const auto t0 = std::chrono::steady_clock::now();
  all_angles(20);
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLES) == 2;}));
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 300ms) << "a lost read stalled the loop";
}

// ---- STOP latch (ADR-0005) --------------------------------------------------------

TEST_F(ArmDriverTest, StopLatchesUntilReleasedAfterTheHold)
{
  start({rclcpp::Parameter("stop_hold_s", 1.5)});
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));

  // From the terminal: no source, not the owner
  size_t stops = frames(protocol::STOP);
  sendType("", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));   // the STOP freed the control

  auto rel = trigger(release_stop_client_);   // inside the hold
  ASSERT_TRUE(rel);
  EXPECT_FALSE(rel->success);
  EXPECT_NE(rel->message.find("release refused"), std::string::npos) << rel->message;

  // Whoever asks, nothing can move the arm
  const std::string latched = " refused: STOP latched (make resume, or call arm/release_stop)";
  auto t = take("web");
  ASSERT_TRUE(t);
  EXPECT_FALSE(t->success);
  EXPECT_EQ(t->message, "take control" + latched);
  EXPECT_FALSE(take("joystick", true)->success);   // not even force
  sendJoints("web", {target(1, 10)});
  auto p = trigger(power_client_);
  EXPECT_FALSE(p->success);
  EXPECT_EQ(p->message, "power on" + latched);
  auto rs = trigger(release_client_);
  EXPECT_FALSE(rs->success);
  EXPECT_EQ(rs->message, "release servos" + latched);
  EXPECT_FALSE(setBool(gripper_client_, true)->success);
  auto ro = setBool(rest_client_, false);   // what zero, park and the scripts do first
  EXPECT_FALSE(ro->success);
  EXPECT_EQ(ro->message, "rest mode off" + latched);
  EXPECT_TRUE(setBool(rest_client_, true)->success);   // entering rest is still fine

  // A second STOP keeps the latch and restarts the hold
  std::this_thread::sleep_for(1600ms);
  stops = frames(protocol::STOP);
  sendType("joystick", ArmCommand::STOP);
  ASSERT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  rel = trigger(release_stop_client_);
  EXPECT_FALSE(rel->success) << "a second STOP must not release, nor shorten the hold";
  EXPECT_EQ(lastStopped(), 1);

  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);
  EXPECT_EQ(frames(protocol::POWER_ON), 0u);
  EXPECT_EQ(frames(protocol::RELEASE_ALL_SERVOS), 0u);
  EXPECT_EQ(frames(protocol::SET_GRIPPER_STATE), 0u);

  // After the hold: the release works and moves nothing
  std::this_thread::sleep_for(1600ms);
  rel = trigger(release_stop_client_);
  ASSERT_TRUE(rel);
  EXPECT_TRUE(rel->success) << rel->message;
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  EXPECT_EQ(trigger(release_stop_client_)->message, "not stopped");
  EXPECT_TRUE(setBool(rest_client_, false)->success);   // make resume's second call
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);   // the refused targets were not kept
  EXPECT_EQ(lastOwner(), "");

  // A new owner and a new command move it again
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 15)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 2;}));
}

// ---- Released joints --------------------------------------------------------------

TEST_F(ArmDriverTest, ReleaseAndLockOneJoint)
{
  start();
  ASSERT_TRUE(waitReleased(""));
  EXPECT_TRUE(releaseJoint(4)->success);
  EXPECT_TRUE(releaseJoint(6)->success);
  EXPECT_TRUE(waitReleased("46"));
  const auto freed = arm_->received(protocol::RELEASE_SERVO);
  ASSERT_EQ(freed.size(), 2u);
  EXPECT_EQ(freed[0].data, mycobot::fake::Bytes{4});
  EXPECT_EQ(freed[1].data, mycobot::fake::Bytes{6});

  EXPECT_TRUE(releaseJoint(4, false)->success);
  EXPECT_TRUE(waitReleased("6"));
  const auto locked = arm_->received(protocol::FOCUS_SERVO);
  ASSERT_EQ(locked.size(), 1u);
  EXPECT_EQ(locked[0].data, mycobot::fake::Bytes{4});

  for (const int joint : {0, 7}) {
    EXPECT_FALSE(releaseJoint(joint)->success);
    EXPECT_FALSE(releaseJoint(joint, false)->success);
  }
  EXPECT_EQ(frames(protocol::RELEASE_SERVO), 2u);
  EXPECT_EQ(frames(protocol::FOCUS_SERVO), 1u);
}

TEST_F(ArmDriverTest, MotionIsRefusedWhileAJointIsFree)
{
  start();
  ASSERT_TRUE(take("web")->success);
  ASSERT_TRUE(releaseJoint(4)->success);
  sendJoints("web", {target(1, 5)});   // another joint: still refused
  sendAll("web", {5, 0, 0, 0, 0, 0});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);
  EXPECT_EQ(frames(protocol::SEND_ANGLES), 0u);
  EXPECT_EQ(lastReleased(), "4");

  ASSERT_TRUE(releaseJoint(4, false)->success);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);   // the refused targets were not kept
  sendJoints("web", {target(1, 5)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
}

TEST_F(ArmDriverTest, PowerOnLocksEveryJoint)
{
  start();
  ASSERT_TRUE(trigger(release_client_)->success);
  ASSERT_TRUE(waitReleased("123456"));
  ASSERT_TRUE(trigger(power_client_)->success);
  EXPECT_TRUE(waitReleased(""));
}

TEST_F(ArmDriverTest, OnlyWebAndScriptTakeTheControlOfAFreeArm)
{
  start();
  ASSERT_TRUE(releaseJoint(2)->success);
  for (const char * source : {"joystick", "mission"}) {
    const auto r = take(source, true);   // not even force
    EXPECT_FALSE(r->success) << source;
    EXPECT_NE(r->message.find("joints released"), std::string::npos) << r->message;
  }
  EXPECT_TRUE(take("web")->success);
  EXPECT_TRUE(take("web", false, true)->success);
  EXPECT_TRUE(take("script", true)->success);
  EXPECT_TRUE(take("script", false, true)->success);
  ASSERT_TRUE(releaseJoint(2, false)->success);
  EXPECT_TRUE(take("mission")->success);
}

TEST_F(ArmDriverTest, ReleaseIsRefusedWhileTheArmMoves)
{
  start({rclcpp::Parameter("command_timeout_ms", 800)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  EXPECT_EQ(releaseJoint(6)->message, "release joint 6 refused: the arm is moving");
  EXPECT_EQ(trigger(release_client_)->message, "release servos refused: the arm is moving");
  EXPECT_EQ(frames(protocol::RELEASE_SERVO), 0u);
  EXPECT_EQ(frames(protocol::RELEASE_ALL_SERVOS), 0u);

  // The watchdog stopped it: free now, and no late stop locks it again
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::STOP) == 1;}));
  ASSERT_TRUE(waitUntil([this] {return releaseJoint(6)->success;}));
  std::this_thread::sleep_for(1s);
  EXPECT_EQ(frames(protocol::STOP), 1u);
  EXPECT_EQ(lastReleased(), "6");
}

TEST_F(ArmDriverTest, ReleaseIsRefusedWhileAMissionHoldsTheControl)
{
  start();
  ASSERT_TRUE(take("mission")->success);
  EXPECT_EQ(releaseJoint(6)->message, "release joint 6 refused: a mission holds the control");
  EXPECT_FALSE(trigger(release_client_)->success);
  ASSERT_TRUE(take("mission", false, true)->success);
  EXPECT_TRUE(releaseJoint(6)->success);
}

TEST_F(ArmDriverTest, AStopLocksTheFreeJointsAndRefusesARelease)
{
  start({rclcpp::Parameter("stop_hold_s", 0.0)});
  ASSERT_TRUE(releaseJoint(3)->success);
  ASSERT_TRUE(waitReleased("3"));
  sendType("", ArmCommand::HALT);
  EXPECT_TRUE(waitReleased(""));

  ASSERT_TRUE(waitUntil([this] {return releaseJoint(3)->success;}));
  ASSERT_TRUE(waitReleased("3"));
  sendType("", ArmCommand::STOP);
  EXPECT_TRUE(waitReleased(""));
  const size_t released = frames(protocol::RELEASE_SERVO);
  const std::string latched = " refused: STOP latched (make resume, or call arm/release_stop)";
  EXPECT_EQ(releaseJoint(3)->message, "release joint 3" + latched);
  EXPECT_EQ(releaseJoint(3, false)->message, "lock joint 3" + latched);
  EXPECT_EQ(frames(protocol::RELEASE_SERVO), released);
}

TEST_F(ArmDriverTest, RestModeAllowsAReleaseButNotALock)
{
  start();
  ASSERT_TRUE(setBool(rest_client_, true)->success);
  EXPECT_TRUE(releaseJoint(5)->success);
  EXPECT_FALSE(releaseJoint(5, false)->success);
  EXPECT_EQ(frames(protocol::FOCUS_SERVO), 0u);
  EXPECT_TRUE(waitReleased("5"));
}

TEST_F(ArmDriverTest, HaltStopsWithoutLatching)
{
  start();
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  ASSERT_TRUE(take("joystick")->success);
  sendJoints("joystick", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));

  const size_t stops = frames(protocol::STOP);
  sendType("joystick", ArmCommand::HALT);   // the stick was let go
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(lastStopped(), 0);
  EXPECT_EQ(lastOwner(), "joystick");   // keeps the control

  sendJoints("joystick", {target(1, 10)});   // and jogs again at once
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 2;}));
}

TEST_F(ArmDriverTest, DeactivateStopsTheArm)
{
  start({rclcpp::Parameter("command_timeout_ms", 60000)});   // no watchdog stop
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));

  const size_t stops = frames(protocol::STOP);
  ASSERT_EQ(driver_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  // Two: the deactivate's own, and the one latchStop asks the serial thread for
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) == stops + 2;}));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::STOP), stops + 2);
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));   // latched, like a STOP
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));

  // Monitoring goes on
  const auto count = [this] {std::lock_guard<std::mutex> lock(mutex_); return joints_.size();};
  const size_t seen = count();
  EXPECT_TRUE(waitUntil([&] {return count() > seen;}));
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);
}

TEST_F(ArmDriverTest, InactiveRefusesMotionButObeysStop)
{
  start({rclcpp::Parameter("stop_hold_s", 0.0)});
  ASSERT_EQ(driver_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  ASSERT_TRUE(trigger(release_stop_client_)->success);   // allowed while inactive
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));

  // Latch released: only the inactive state refuses now
  const std::string inactive =
    " refused: arm_driver inactive (ros2 lifecycle set /arm_driver activate)";
  auto t = take("web", true);
  ASSERT_TRUE(t);
  EXPECT_FALSE(t->success);
  EXPECT_EQ(t->message, "take control" + inactive);
  EXPECT_EQ(trigger(power_client_)->message, "power on" + inactive);
  EXPECT_EQ(trigger(release_client_)->message, "release servos" + inactive);
  EXPECT_EQ(setBool(gripper_client_, true)->message, "set gripper" + inactive);
  EXPECT_EQ(setBool(rest_client_, false)->message, "rest mode off" + inactive);
  EXPECT_TRUE(setBool(rest_client_, true)->success);   // entering rest is fine
  // The control gate refuses it too (free control): onCommand's inactive check is a backstop
  sendJoints("web", {target(1, 5)});

  std_msgs::msg::ColorRGBA led;
  led.g = 1.0f;
  led_pub_->publish(led);
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SET_COLOR) == 1;}));
  size_t stops = frames(protocol::STOP);
  sendType("web", ArmCommand::HALT);
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  stops = frames(protocol::STOP);
  sendType("web", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));

  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);
  EXPECT_EQ(frames(protocol::POWER_ON), 0u);
  EXPECT_EQ(frames(protocol::RELEASE_ALL_SERVOS), 0u);
  EXPECT_EQ(frames(protocol::SET_GRIPPER_STATE), 0u);

  // Active again (latch and rest released): it moves
  ASSERT_EQ(driver_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(trigger(release_stop_client_)->success);
  ASSERT_TRUE(setBool(rest_client_, false)->success);
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
}

TEST_F(ArmDriverTest, CleanupClosesPortAndReconfigures)
{
  const size_t closed = portOpenCount();
  start({rclcpp::Parameter("stop_hold_s", 0.0)});
  EXPECT_EQ(portOpenCount(), closed + 1);
  const auto count = [this] {std::lock_guard<std::mutex> lock(mutex_); return joints_.size();};
  ASSERT_TRUE(waitUntil([&] {return count() > 0;}));
  ASSERT_EQ(driver_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(driver_->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(portOpenCount(), closed);   // the port is closed

  // Monitoring stopped
  std::this_thread::sleep_for(300ms);
  const size_t seen = count();
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(count(), seen);

  // The port opens again; the new configure publishes the latch from the deactivate
  const auto stopped = [this] {std::lock_guard<std::mutex> lock(mutex_); return stopped_.size();};
  const size_t published = stopped();
  arm_->unlock();   // PtyArm keeps the port open, so TIOCEXCL outlives the close
  ASSERT_EQ(driver_->configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(waitUntil([&] {return count() > seen;}));
  ASSERT_TRUE(waitUntil([&] {return stopped() > published;}));
  EXPECT_EQ(lastStopped(), 1);
  ASSERT_EQ(driver_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(trigger(release_stop_client_)->success);
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
}

TEST_F(ArmDriverTest, ShutdownFromActiveStops)
{
  start({rclcpp::Parameter("command_timeout_ms", 60000)});   // no watchdog stop
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));

  const size_t stops = frames(protocol::STOP);
  ASSERT_EQ(driver_->shutdown().id(), State::PRIMARY_STATE_FINALIZED);
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
}

TEST_F(ArmDriverTest, StopHoldDefaultsToThreeSeconds)
{
  start();
  sendType("web", ArmCommand::STOP);
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  std::this_thread::sleep_for(2s);   // well inside the 3 s, even on a loaded runner
  EXPECT_FALSE(trigger(release_stop_client_)->success);
  std::this_thread::sleep_for(1300ms);
  EXPECT_TRUE(trigger(release_stop_client_)->success);
}

TEST_F(ArmDriverTest, WatchdogStopsOnceWhenCommandsStop)
{
  start({rclcpp::Parameter("command_timeout_ms", 100)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::STOP) == 1;}));
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(frames(protocol::STOP), 1u);   // once, not on every pass
}

// ---- Pi link (arm/heartbeat) ------------------------------------------------------
// The command watchdog is off (60 s) in these tests: any STOP comes from the heartbeat check.

TEST_F(ArmDriverTest, HeartbeatLossMidMoveLatchesAStopOnce)
{
  start({rclcpp::Parameter("heartbeat_timeout_ms", 150),
      rclcpp::Parameter("command_timeout_ms", 60000)});
  startHeartbeats();
  ASSERT_TRUE(waitUntil([this] {return take("web")->success;}));   // once the first one came
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(frames(protocol::STOP), 0u) << "a STOP while the heartbeats came";

  stopHeartbeats();   // the cable pulled
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::STOP) == 1;}));
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  EXPECT_FALSE(take("web")->success) << "the STOP did not latch";
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(frames(protocol::STOP), 1u);   // once: the latch freed the control
}

TEST_F(ArmDriverTest, NoHeartbeatRefusesThePiClientsTheControl)
{
  // The Pi is not heard: web and mission could not stop the arm, so they do not get it
  start({rclcpp::Parameter("heartbeat_timeout_ms", 150)});
  auto web = take("web");
  ASSERT_TRUE(web);
  EXPECT_FALSE(web->success);
  EXPECT_NE(web->message.find("no heartbeat from the Pi"), std::string::npos) << web->message;
  EXPECT_FALSE(take("mission", true)->success) << "force must not get past it";
  EXPECT_TRUE(waitUntil([this] {return lastOwner().empty();}));
  EXPECT_TRUE(take("joystick")->success) << "the joystick works without the Pi";
  ASSERT_TRUE(take("joystick", false, true)->success);

  startHeartbeats();   // the cable back: the Pi's clients get the control again
  EXPECT_TRUE(waitUntil([this] {return take("mission")->success;}));
  EXPECT_EQ(frames(protocol::STOP), 0u);
}

TEST_F(ArmDriverTest, HeartbeatLossDoesNotStopTheJoystick)
{
  // The joystick is on the Jetson: it works with the Pi off
  start({rclcpp::Parameter("heartbeat_timeout_ms", 150),
      rclcpp::Parameter("command_timeout_ms", 60000)});
  ASSERT_TRUE(take("joystick")->success);
  sendJoints("joystick", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  std::this_thread::sleep_for(600ms);
  EXPECT_EQ(frames(protocol::STOP), 0u);
  EXPECT_NE(lastStopped(), 1);
}

TEST_F(ArmDriverTest, HeartbeatLossDoesNotStopAnIdleArm)
{
  // The Pi rebooted or the cable pulled with the arm still: nothing to stop, no latch to release
  start({rclcpp::Parameter("heartbeat_timeout_ms", 150)});
  startHeartbeats();
  ASSERT_TRUE(waitUntil([this] {return take("web")->success;}));
  stopHeartbeats();
  std::this_thread::sleep_for(600ms);
  EXPECT_EQ(frames(protocol::STOP), 0u);
  EXPECT_NE(lastStopped(), 1);
}

TEST_F(ArmDriverTest, HeartbeatCheckIsOffAtZero)
{
  start({rclcpp::Parameter("heartbeat_timeout_ms", 0),
      rclcpp::Parameter("command_timeout_ms", 60000)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  std::this_thread::sleep_for(600ms);
  EXPECT_EQ(frames(protocol::STOP), 0u);
  EXPECT_NE(lastStopped(), 1);
}

// ---- Rest mode and services -------------------------------------------------------

TEST_F(ArmDriverTest, RestModeRefusesMotionUntilLeft)
{
  start({rclcpp::Parameter("read_only", true)});
  EXPECT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !read_only_.empty() && read_only_.back();
      }));
  ASSERT_TRUE(take("web")->success);

  auto r = trigger(power_client_);
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->message, "power on refused: rest mode (call arm/set_read_only false)");
  auto g = setBool(gripper_client_, true);
  ASSERT_TRUE(g);
  EXPECT_FALSE(g->success);
  EXPECT_EQ(g->message, "set gripper refused: rest mode (call arm/set_read_only false)");
  sendJoints("web", {target(1, 5)});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);
  EXPECT_EQ(frames(protocol::POWER_ON), 0u);
  EXPECT_EQ(frames(protocol::SET_GRIPPER_STATE), 0u);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_FALSE(joints_.empty());   // still monitoring
  }

  g = setBool(rest_client_, false);
  ASSERT_TRUE(g);
  EXPECT_TRUE(g->success);
  EXPECT_EQ(g->message, "rest mode off");
  EXPECT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !read_only_.back();
      }));
  r = trigger(power_client_);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->message, "power on");
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::POWER_ON) == 1;}));

  g = setBool(rest_client_, true);
  EXPECT_EQ(g->message, "rest mode on");
}

TEST_F(ArmDriverTest, GripperReleaseAndLed)
{
  start();
  auto g = setBool(gripper_client_, true);
  ASSERT_TRUE(g);
  EXPECT_TRUE(g->success);
  EXPECT_EQ(g->message, "close gripper");
  g = setBool(gripper_client_, false);
  EXPECT_EQ(g->message, "open gripper");
  // The reply comes once the frame is written; the fake arm reads it in its own thread
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SET_GRIPPER_STATE) == 2;}));
  const auto gripper = arm_->received(protocol::SET_GRIPPER_STATE);
  ASSERT_EQ(gripper.size(), 2u);
  EXPECT_EQ(gripper[0].data, (mycobot::fake::Bytes{1, 50}));
  EXPECT_EQ(gripper[1].data, (mycobot::fake::Bytes{0, 50}));

  const auto r = trigger(release_client_);
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->message, "release servos");
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::RELEASE_ALL_SERVOS) == 1;}));

  std_msgs::msg::ColorRGBA colour;
  colour.r = 2.0f;    // clamped to 1
  colour.g = 0.5f;
  colour.b = -1.0f;   // clamped to 0
  led_pub_->publish(colour);
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SET_COLOR) == 1;}));
  EXPECT_EQ(arm_->received(protocol::SET_COLOR)[0].data, (mycobot::fake::Bytes{255, 128, 0}));
}

TEST_F(ArmDriverTest, GetGripperReadsOpenEmptyAndOnAnObject)
{
  start();
  auto r = getGripper();
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->value, 98);
  EXPECT_EQ(r->message, "read gripper");

  ASSERT_TRUE(setBool(gripper_client_, true)->success);
  EXPECT_EQ(getGripper()->value, 1);

  ASSERT_TRUE(setBool(gripper_client_, false)->success);
  arm_->update([](auto & s) {s.gripperClosesAt = 59;});
  ASSERT_TRUE(setBool(gripper_client_, true)->success);
  EXPECT_EQ(getGripper()->value, 59);
}

TEST_F(ArmDriverTest, GripperIsReadOnlyOnDemand)
{
  start();
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(frames(protocol::GET_GRIPPER_VALUE), 0u);
  ASSERT_TRUE(getGripper()->success);
  EXPECT_EQ(frames(protocol::GET_GRIPPER_VALUE), 1u);
}

// No value is not a closed gripper: the service fails, after one short try.
TEST_F(ArmDriverTest, GetGripperFailsWithoutAValidReply)
{
  start();
  arm_->update([](auto & s) {s.gripper = 255;});
  auto r = getGripper();
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->message, "read gripper failed: no valid reply from the arm");

  arm_->update([](auto & s) {s.silent = true;});
  r = getGripper();
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(frames(protocol::GET_GRIPPER_VALUE), 2u) << "it tried again";
}

// Reading moves nothing: allowed where set_gripper is refused.
TEST_F(ArmDriverTest, GetGripperWorksInRestStoppedAndInactive)
{
  start({rclcpp::Parameter("read_only", true)});
  EXPECT_FALSE(setBool(gripper_client_, true)->success);
  EXPECT_TRUE(getGripper()->success);

  ASSERT_TRUE(setBool(rest_client_, false)->success);
  sendType("web", ArmCommand::STOP);
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  EXPECT_FALSE(setBool(gripper_client_, true)->success);
  EXPECT_TRUE(getGripper()->success);

  ASSERT_EQ(driver_->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(getGripper()->success);
}

// The real arm can lose a gripper command when another frame comes right behind it: nothing
// may go out before command_gap_ms.
TEST_F(ArmDriverTest, NothingFollowsAGripperCommandBeforeTheGap)
{
  start({rclcpp::Parameter("command_gap_ms", 400)});
  auto request = std::make_shared<SetBool::Request>();
  request->data = true;
  ASSERT_TRUE(gripper_client_->wait_for_service(5s));
  auto answer = gripper_client_->async_send_request(request);
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SET_GRIPPER_STATE) == 1;}));
  std::this_thread::sleep_for(250ms);   // the idle angle reads come every 50 ms
  EXPECT_EQ(arm_->received().back().cmd, protocol::SET_GRIPPER_STATE);
  ASSERT_EQ(answer.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(answer.get()->success);
}

TEST_F(ArmDriverTest, LostPortFailsTheServiceAndKeepsRunning)
{
  // Without the feedback latch, so power_on reaches the dead port
  start({rclcpp::Parameter("feedback_timeout_s", 0.0)});
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !joints_.empty();
      }));
  arm_.reset();   // the cable is gone: every write fails with EIO
  std::this_thread::sleep_for(300ms);   // the serial loop logs its errors and goes on
  const auto r = trigger(power_client_);
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->message.rfind("power on failed: ", 0), 0u) << r->message;
}

// ---- Fault injection: bad data and serial loss ------------------------------------

TEST_F(ArmDriverTest, NonFiniteAnglesAreDroppedAndDoNotFeedTheWatchdog)
{
  start({rclcpp::Parameter("command_timeout_ms", 200)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));

  // A buggy client streams NaN and inf: nothing reaches the port, and the watchdog still stops
  // the arm, as if the client had gone quiet
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  constexpr double inf = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 12; ++i) {
    sendJoints("web", {target(1, nan)});
    sendAll("web", {0, inf, 0, 0, 0, 0});
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GE(frames(protocol::STOP), 1u) << "bad commands kept the watchdog from stopping the arm";
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);
  EXPECT_EQ(frames(protocol::SEND_ANGLES), 0u);

  // A whole command is dropped, its good targets too: half a command is not what the client meant
  sendJoints("web", {target(2, 10), target(3, nan)});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);

  // The driver keeps serving: the next good command moves, and a STOP latches
  sendJoints("web", {target(1, 10)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 2;}));
  const size_t stops = frames(protocol::STOP);
  sendType("web", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}));
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
}

TEST_F(ArmDriverTest, NonFiniteAnglesDoNotKeepTheControl)
{
  start({rclcpp::Parameter("control_idle_s", 0.3)});
  ASSERT_TRUE(take("web")->success);
  ASSERT_TRUE(waitUntil([this] {return lastOwner() == "web";}));
  for (int i = 0; i < 12; ++i) {   // 0.6 s, twice control_idle_s
    sendJoints("web", {target(1, std::numeric_limits<double>::quiet_NaN())});
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_EQ(lastOwner(), "") << "bad commands kept the lease alive";
}

TEST_F(ArmDriverTest, AnglesOutOfTheLimitsAreClamped)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 500)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  EXPECT_EQ(mycobot::fake::readInt16(arm_->received(protocol::SEND_ANGLE)[0].data, 1), 16600);

  sendAll("web", {-500, 0, 0, 0, 0, 0});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLES) == 1;}));
  EXPECT_EQ(mycobot::fake::readInt16(arm_->received(protocol::SEND_ANGLES)[0].data, 0), -16600);
  EXPECT_NEAR(arm_->state().angles[0], -166.0, 1e-9);   // J1's limit, mycobot::JOINT_LIMITS
}

TEST_F(ArmDriverTest, PoseIntoTheTableIsNotSent)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  ASSERT_TRUE(take("web")->success);
  sendAll("web", {0, -130, 0, 0, 0, 0});   // the tool below TABLE_MARGIN_MM
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLES), 0u);
  EXPECT_EQ(arm_->state().angles, mycobot::ZERO_ANGLES);

  // Not an error: the driver goes on, and a STOP still latches
  sendAll("web", {10, 0, 0, 0, 0, 0});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLES) == 1;}));
  sendType("web", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
}

TEST_F(ArmDriverTest, MotionFromAWrongSourceIsIgnored)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  // Free control: no source moves the arm, not even an empty one
  sendJoints("", {target(1, 5)});
  sendJoints("intruder", {target(1, 5)});
  sendAll("mission", {5, 0, 0, 0, 0, 0});
  // Owned: only the exact name passes
  ASSERT_TRUE(take("web")->success);
  sendJoints("Web", {target(1, 5)});
  sendJoints("web ", {target(1, 5)});
  sendJoints("", {target(1, 5)});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 0u);
  EXPECT_EQ(frames(protocol::SEND_ANGLES), 0u);
  EXPECT_EQ(lastOwner(), "web");

  // A STOP from a wrong source still stops: STOP is obeyed from anyone (ADR-0002)
  sendType("intruder", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));
}

TEST_F(ArmDriverTest, SerialLossDuringAMoveStopsFeedbackAndStopStillLatches)
{
  start({rclcpp::Parameter("command_timeout_ms", 5000)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  const auto count = [this] {std::lock_guard<std::mutex> lock(mutex_); return joints_.size();};
  ASSERT_TRUE(waitUntil([&] {return count() > 0;}));

  arm_.reset();   // the cable is pulled mid-move
  // No more /joint_states: clients see them go stale (ADR-0004) and stop
  std::this_thread::sleep_for(300ms);
  const size_t seen = count();
  std::this_thread::sleep_for(500ms);
  EXPECT_EQ(count(), seen);

  // The node still answers, and a STOP latches with nothing to write to: motion stays refused
  // when the cable comes back, until a person releases it
  sendType("web", ArmCommand::STOP);
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}));
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));
  const auto t = take("web");
  ASSERT_TRUE(t);
  EXPECT_FALSE(t->success);
}

// ---- Feedback loss latches a STOP -------------------------------------------------

TEST_F(ArmDriverTest, FeedbackLossLatchesAStopUntilTheLinkIsBackAndAPersonReleases)
{
  start({
    rclcpp::Parameter("command_timeout_ms", 30000),
    rclcpp::Parameter("feedback_timeout_s", 0.5),
    rclcpp::Parameter("stop_hold_s", 0.0)});
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 5)});
  ASSERT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 1;}));
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));   // the latched false at configure

  // The link goes dead mid-move: the arm hears nothing back
  arm_->update([](auto & s) {s.silent = true;});
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 1;}, 10s)) << "no latch on feedback loss";
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::STOP) >= 1;}, 10s));

  // While it is lost, nobody can release the latch, and the client stream is ignored
  const auto refused = trigger(release_stop_client_);
  ASSERT_TRUE(refused);
  EXPECT_FALSE(refused->success);
  EXPECT_NE(refused->message.find("feedback"), std::string::npos) << refused->message;
  sendJoints("web", {target(1, 20)});

  // The link comes back: the stop is sent again, the latch holds and nothing moves
  const size_t stops = frames(protocol::STOP);
  arm_->update([](auto & s) {s.silent = false;});
  EXPECT_TRUE(waitUntil([&] {return frames(protocol::STOP) > stops;}, 10s));
  sendJoints("web", {target(1, 20)});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);
  EXPECT_EQ(lastStopped(), 1);

  // A person releases it: it moves only after a new take and a new command
  const auto released = trigger(release_stop_client_);
  ASSERT_TRUE(released);
  EXPECT_TRUE(released->success) << released->message;
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(frames(protocol::SEND_ANGLE), 1u);
  ASSERT_TRUE(take("web")->success);
  sendJoints("web", {target(1, 20)});
  EXPECT_TRUE(waitUntil([this] {return frames(protocol::SEND_ANGLE) == 2;}));
}

TEST_F(ArmDriverTest, ClosedPortLatchesAStopOnItsOwn)
{
  start({rclcpp::Parameter("feedback_timeout_s", 0.5)});
  ASSERT_TRUE(take("web")->success);
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !joints_.empty();
      }));
  arm_.reset();   // every write fails with EIO: publishAngles is never reached
  EXPECT_TRUE(waitUntil([this] {return lastStopped() == 1;}, 5s));
  EXPECT_TRUE(waitUntil([this] {return lastOwner() == "";}));
  const auto t = take("web");
  ASSERT_TRUE(t);
  EXPECT_FALSE(t->success);
}

TEST_F(ArmDriverTest, FeedbackTimeoutZeroLeavesTheLatchOff)
{
  arm_->update([](auto & s) {s.silent = true;});
  start({rclcpp::Parameter("feedback_timeout_s", 0.0)});
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  std::this_thread::sleep_for(2s);
  EXPECT_EQ(lastStopped(), 0);
}

TEST_F(ArmDriverTest, DeadLinkLatchesWithinAboutASecondOfTheTimeout)
{
  // Temperatures every 0.2 s (the fixture): the worst case, a slow read in every pass
  start({rclcpp::Parameter("feedback_timeout_s", 1.0)});
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 0;}));
  ASSERT_TRUE(
    waitUntil(
      [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return !joints_.empty();
      }));
  const auto lost = std::chrono::steady_clock::now();
  arm_->update([](auto & s) {s.silent = true;});
  ASSERT_TRUE(waitUntil([this] {return lastStopped() == 1;}, 8s));
  // Each read of a dead link waits ~0.6 s (angles) or ~2 s (temperatures, voltages): without
  // skipping them the latch came ~4.4 s after the loss
  EXPECT_LT(std::chrono::steady_clock::now() - lost, 2500ms);

  // Temperatures and voltages are still published, invalid, without waiting on the port
  size_t temps = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    temps = temps_.size();
  }
  ASSERT_TRUE(
    waitUntil(
      [&] {
        std::lock_guard<std::mutex> lock(mutex_);
        return temps_.size() >= temps + 2;
      }));
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_FALSE(temps_.back().valid);
  EXPECT_FALSE(volts_.back().valid);
}
