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

#include "braco_driver/arm_driver.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"

using namespace std::chrono_literals;

namespace braco_driver
{

namespace
{

constexpr int ANGLE_READ_RETRIES = 1;
constexpr auto ANGLE_READ_TIMEOUT = 30ms;  // no reply by then: skip this read
// One short try, like the angles: a STOP cannot reach the port while a read waits
constexpr int GRIPPER_READ_RETRIES = 1;
constexpr auto GRIPPER_READ_TIMEOUT = 30ms;   // a read takes ~10 ms, 15 ms at most (2026-12-10)
constexpr double DEG_TO_RAD = M_PI / 180.0;
constexpr const char * INACTIVE =
  " refused: arm_driver inactive (ros2 lifecycle set /arm_driver activate)";
constexpr uint8_t ALL_JOINTS = 0x3F;   // J1..J6, one bit each
constexpr const char * JOINTS_FREE =
  "joints released: lock them first (arm/power_on or make zero, hold the arm)";
constexpr const char * LATCHED = " refused: STOP latched (make resume, or call arm/release_stop)";

// True when every angle of a motion command is a finite number. The library refuses NaN
// and inf too, but only on the serial thread, after the command has fed the watchdog and the lease
bool anglesAreFinite(const braco_interfaces::msg::ArmCommand & msg)
{
  using braco_interfaces::msg::ArmCommand;
  if (msg.type == ArmCommand::JOINTS) {
    return std::all_of(
      msg.targets.begin(), msg.targets.end(),
      [](const auto & t) {return std::isfinite(t.angle_deg);});
  }
  if (msg.type == ArmCommand::ALL_ANGLES) {
    return std::all_of(
      msg.angles_deg.begin(), msg.angles_deg.end(),
      [](double a) {return std::isfinite(a);});
  }
  return true;
}

}  // namespace

ArmDriver::ArmDriver(const rclcpp::NodeOptions & options)
: LifecycleNode("arm_driver", options)
{
  // Declared here, read below: settable before configure
  declare_parameter<std::string>("port", mycobot::MyCobot280::DEFAULT_PORT);
  declare_parameter<int>("baud", mycobot::MyCobot280::DEFAULT_BAUD);
  declare_parameter<double>("state_rate_hz", 20.0);
  declare_parameter<double>("temp_period_s", 2.0);
  declare_parameter<int>("command_timeout_ms", 300);
  declare_parameter<int>("gripper_speed", 50);
  declare_parameter<int>("command_gap_ms", 25);
  declare_parameter<double>("control_idle_s", 5.0);
  declare_parameter<double>("stop_hold_s", 3.0);
  declare_parameter<double>("feedback_timeout_s", 1.0);
  declare_parameter<int>("heartbeat_timeout_ms", 150);   // 0: off
  declare_parameter<bool>("read_only", false);
}

ArmDriver::CallbackReturn ArmDriver::on_configure(const rclcpp_lifecycle::State &)
{
  const auto port = get_parameter("port").as_string();
  const auto baud = get_parameter("baud").as_int();
  state_period_ = std::chrono::duration<double>(
    1.0 / get_parameter("state_rate_hz").as_double());
  temp_period_ = std::chrono::duration<double>(get_parameter("temp_period_s").as_double());
  command_timeout_ = std::chrono::milliseconds(get_parameter("command_timeout_ms").as_int());
  gripper_speed_ = static_cast<int>(get_parameter("gripper_speed").as_int());
  // Pause after each serial command (motion, stop, LED).
  command_gap_ = std::chrono::milliseconds(
    std::max<int64_t>(0, get_parameter("command_gap_ms").as_int()));
  control_idle_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(get_parameter("control_idle_s").as_double()));
  stop_hold_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(std::max(0.0, get_parameter("stop_hold_s").as_double())));
  feedback_timeout_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(
      std::max(0.0, get_parameter("feedback_timeout_s").as_double())));
  heartbeat_timeout_ = std::chrono::milliseconds(
    std::max<int64_t>(0, get_parameter("heartbeat_timeout_ms").as_int()));

  try {
    mc_ = std::make_unique<mycobot::MyCobot280>(port, static_cast<int>(baud));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "cannot open %s: %s", port.c_str(), e.what());
    return CallbackReturn::FAILURE;   // stays unconfigured
  }
  RCLCPP_INFO(
    get_logger(), "serial port %s open at %ld baud, command gap %d ms", port.c_str(), baud,
    static_cast<int>(command_gap_.count()));

  joint_pub_ = plainPublisher<sensor_msgs::msg::JointState>("joint_states", 10);
  temp_pub_ = plainPublisher<ServoTemperatures>("arm/servo_temperatures", 10);
  volt_pub_ = plainPublisher<ServoVoltages>("arm/servo_voltages", 10);

  stopped_pub_ = plainPublisher<std_msgs::msg::Bool>(
    "arm/stopped", rclcpp::QoS(1).transient_local());
  publishStopped(stopped_);   // a latch survives cleanup (ADR-0005)
  release_stop_srv_ = create_service<std_srvs::srv::Trigger>(
    "arm/release_stop",
    [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      releaseStop(res->success, res->message);
    });

  released_pub_ = plainPublisher<ReleasedJoints>(
    "arm/released_joints", rclcpp::QoS(1).transient_local());
  publishReleased();

  read_only_pub_ = plainPublisher<std_msgs::msg::Bool>(
    "arm/read_only", rclcpp::QoS(1).transient_local());
  setReadOnly(get_parameter("read_only").as_bool());

  read_only_srv_ = create_service<std_srvs::srv::SetBool>(
    "arm/set_read_only",
    [this](std_srvs::srv::SetBool::Request::ConstSharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res) {
      // Leaving rest would not move the arm, but zero/park/scripts do it right before moving
      if (!req->data && refuseWhileStopped(res->success, res->message, "rest mode off")) {
        return;
      }
      setReadOnly(req->data);
      res->success = true;
      res->message = req->data ? "rest mode on" : "rest mode off";
    });

  owner_pub_ = plainPublisher<std_msgs::msg::String>(
    "arm/control_owner", rclcpp::QoS(1).transient_local());
  publishOwner("");
  take_control_srv_ = create_service<TakeControl>(
    "arm/take_control",
    [this](TakeControl::Request::ConstSharedPtr req, TakeControl::Response::SharedPtr res) {
      onTakeControl(*req, *res);
    });

  command_sub_ = create_subscription<ArmCommand>(
    "arm/command", 10, [this](ArmCommand::ConstSharedPtr msg) {onCommand(*msg);});
  led_sub_ = create_subscription<std_msgs::msg::ColorRGBA>(
    "arm/led", 10, [this](std_msgs::msg::ColorRGBA::ConstSharedPtr msg) {onLed(*msg);});
  // The Pi's sign of life: only the time it arrives counts, on this machine's clock
  heartbeat_sub_ = create_subscription<std_msgs::msg::Empty>(
    "arm/heartbeat", 1, [this](std_msgs::msg::Empty::ConstSharedPtr) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_heartbeat_ = std::chrono::steady_clock::now();
    });

  power_srv_ = create_service<std_srvs::srv::Trigger>(
    "arm/power_on",
    [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      if (refuseInRest(res->success, res->message, "power on")) {return;}
      runSerial(
        res->success, res->message, "power on",
        [this]() {
          mc_->powerOn();
          setReleased(0);
        });
    });
  release_srv_ = create_service<std_srvs::srv::Trigger>(
    "arm/release_servos",
    [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res) {
      // Free joints drop under gravity: that is motion too
      if (refuseRelease(res->success, res->message, "release servos")) {return;}
      runSerial(
        res->success, res->message, "release servos",
        [this]() {
          mc_->releaseAllServos();
          setReleased(ALL_JOINTS);
          std::this_thread::sleep_for(command_gap_);
        });
    });
  release_joint_srv_ = create_service<ReleaseJoint>(
    "arm/release_joint",
    [this](ReleaseJoint::Request::ConstSharedPtr req, ReleaseJoint::Response::SharedPtr res) {
      onReleaseJoint(*req, *res);
    });
  gripper_srv_ = create_service<std_srvs::srv::SetBool>(
    "arm/set_gripper",
    [this](std_srvs::srv::SetBool::Request::ConstSharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res) {
      if (refuseInRest(res->success, res->message, "set gripper")) {return;}
      const int state = req->data ? 1 : 0;
      runSerial(
        res->success, res->message, req->data ? "close gripper" : "open gripper",
        [this, state]() {
          mc_->setGripperState(state, gripper_speed_);
          // Keeps the port: a read right behind the command made the arm lose 5 of 40 of
          // them, 0 of 40 after 25 ms (real arm, 2026-12-10)
          std::this_thread::sleep_for(command_gap_);
        });
    });
  get_gripper_srv_ = create_service<GetGripper>(
    "arm/get_gripper",
    [this](GetGripper::Request::ConstSharedPtr, GetGripper::Response::SharedPtr res) {
      runSerial(
        res->success, res->message, "read gripper",
        [this, &res]() {
          const auto value = mc_->getGripperValue(GRIPPER_READ_RETRIES, GRIPPER_READ_TIMEOUT);
          // Thrown, so runSerial answers success false: a 0 would read as "closed"
          if (!value) {throw std::runtime_error("no valid reply from the arm");}
          res->value = static_cast<uint8_t>(*value);
        });
    });

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_feedback_ = std::chrono::steady_clock::now();   // the timeout counts from the port open
    feedback_lost_ = false;
  }
  link_ok_ = true;   // before the serial thread starts: it is the only one to touch them after
  angle_misses_ = 0;
  running_ = true;
  serial_thread_ = std::thread([this]() {serialLoop();});   // monitoring starts here
  return CallbackReturn::SUCCESS;
}

ArmDriver::CallbackReturn ArmDriver::on_activate(const rclcpp_lifecycle::State &)
{
  active_ = true;
  if (stopped_) {
    RCLCPP_WARN(get_logger(), "active, but STOP latched: motion refused until released");
  } else {
    RCLCPP_INFO(get_logger(), "active: motion accepted");
  }
  return CallbackReturn::SUCCESS;
}

ArmDriver::CallbackReturn ArmDriver::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;   // first: the serial thread drops motion from now on (serviceCommands)
  latchStop("lifecycle");
  // If it fails, motion is refused anyway and the serial thread retries latchStop's stop
  stopArm();
  RCLCPP_WARN(get_logger(), "inactive: arm stopped, monitoring only");
  return CallbackReturn::SUCCESS;
}

ArmDriver::CallbackReturn ArmDriver::on_cleanup(const rclcpp_lifecycle::State &)
{
  stopSerialThread();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    stop_requested_ = false;
    pending_joints_.clear();
    pending_all_.reset();
    pending_led_.reset();
    control_.clear();
    last_owner_.clear();
  }
  command_sub_.reset();
  led_sub_.reset();
  power_srv_.reset();
  release_srv_.reset();
  release_joint_srv_.reset();
  gripper_srv_.reset();
  get_gripper_srv_.reset();
  read_only_srv_.reset();
  take_control_srv_.reset();
  release_stop_srv_.reset();
  joint_pub_.reset();
  temp_pub_.reset();
  volt_pub_.reset();
  read_only_pub_.reset();
  owner_pub_.reset();
  stopped_pub_.reset();
  released_pub_.reset();
  mc_.reset();
  RCLCPP_INFO(get_logger(), "unconfigured: serial port closed");
  return CallbackReturn::SUCCESS;
}

ArmDriver::CallbackReturn ArmDriver::on_shutdown(const rclcpp_lifecycle::State & state)
{
  if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {on_deactivate(state);}
  if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {on_cleanup(state);}
  return CallbackReturn::SUCCESS;
}

ArmDriver::CallbackReturn ArmDriver::on_error(const rclcpp_lifecycle::State & state)
{
  RCLCPP_ERROR(get_logger(), "transition failed: stopping the arm and closing the port");
  active_ = false;
  stopSerialThread();
  stopArm();
  on_cleanup(state);
  return CallbackReturn::SUCCESS;   // back to unconfigured
}

ArmDriver::~ArmDriver()
{
  stopSerialThread();
  stopArm();   // whatever ended the node, leave the arm stopped
}

void ArmDriver::stopSerialThread()
{
  running_ = false;
  if (serial_thread_.joinable()) {serial_thread_.join();}
}

void ArmDriver::sendStop()
{
  mc_->stop();
  moving_ = false;
  setReleased(0);
}

void ArmDriver::stopArm()
{
  if (!mc_) {return;}   // port not open
  try {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    sendStop();
    RCLCPP_INFO(get_logger(), "arm stopped");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "could not send stop: %s", e.what());
  }
}

// ---- Callbacks (executor thread): only record what was asked ---------------

void ArmDriver::setReadOnly(bool on)
{
  const bool changed = read_only_.exchange(on) != on;
  if (on) {clearPending();}
  std_msgs::msg::Bool msg;
  msg.data = on;
  read_only_pub_->publish(msg);
  if (changed || on) {
    RCLCPP_INFO(
      get_logger(), on ? "rest mode ON: monitoring only, motion refused" :
      "rest mode OFF: motion accepted");
  }
}

bool ArmDriver::refuseWhileStopped(bool & success, std::string & message, const char * what)
{
  if (active_ && !stopped_) {return false;}
  success = false;
  message = std::string(what) + (!active_ ? INACTIVE : LATCHED);
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
  return true;
}

bool ArmDriver::refuseInRest(bool & success, std::string & message, const char * what)
{
  if (refuseWhileStopped(success, message, what)) {return true;}
  if (!read_only_) {return false;}
  success = false;
  message = std::string(what) + " refused: rest mode (call arm/set_read_only false)";
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
  return true;
}

bool ArmDriver::refuseRelease(bool & success, std::string & message, const char * what)
{
  if (refuseWhileStopped(success, message, what)) {return true;}
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (control_.owner() == "mission") {
      message = std::string(what) + " refused: a mission holds the control";
    } else if (moving_ || stop_requested_ || pending_all_ || !pending_joints_.empty()) {
      message = std::string(what) + " refused: the arm is moving";
    } else {
      return false;
    }
  }
  success = false;
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
  return true;
}

void ArmDriver::onReleaseJoint(const ReleaseJoint::Request & req, ReleaseJoint::Response & res)
{
  const std::string what =
    (req.release ? "release joint " : "lock joint ") + std::to_string(req.joint);
  if (req.joint < 1 || req.joint > 6) {
    res.success = false;
    res.message = what + " refused: the joints are 1 to 6";
    RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
    return;
  }
  // Rest mode keeps the servos cool: no torque back on, as for power_on
  if (req.release ? refuseRelease(res.success, res.message, what.c_str()) :
    refuseInRest(res.success, res.message, what.c_str()))
  {
    return;
  }
  const auto bit = static_cast<uint8_t>(1u << (req.joint - 1));
  runSerial(
    res.success, res.message, what.c_str(),
    [this, &req, bit]() {
      if (req.release) {
        mc_->releaseServo(req.joint);
        setReleased(released_ | bit);
      } else {
        mc_->focusServo(req.joint);
        setReleased(released_ & ~bit);
      }
      std::this_thread::sleep_for(command_gap_);
    });
}

void ArmDriver::setReleased(uint8_t joints)
{
  if (released_.exchange(joints) != joints) {publishReleased();}
}

void ArmDriver::publishReleased()
{
  if (!released_pub_) {return;}
  ReleasedJoints msg;
  for (size_t i = 0; i < msg.released.size(); ++i) {
    msg.released[i] = (released_ >> i) & 1u;
  }
  released_pub_->publish(msg);
}

void ArmDriver::publishOwner(const std::string & owner)
{
  std_msgs::msg::String msg;
  msg.data = owner;
  owner_pub_->publish(msg);
}

void ArmDriver::publishStopped(bool on)
{
  std_msgs::msg::Bool msg;
  msg.data = on;
  stopped_pub_->publish(msg);
}

void ArmDriver::latchStop(const std::string & source)
{
  bool was_stopped = false;
  std::string dropped;
  {
    // Under the lock, like releaseStop: the serial thread latches too (feedback loss),
    // so a release cannot clear a latch that came in between its check and its clear
    std::lock_guard<std::mutex> lock(state_mutex_);
    was_stopped = stopped_.exchange(true);
    if (!was_stopped) {publishStopped(true);}
    stop_requested_ = true;
    pending_joints_.clear();
    pending_all_.reset();
    last_stop_ = std::chrono::steady_clock::now();   // a second STOP restarts the hold
    dropped = control_.clear();
    if (!dropped.empty() || !last_owner_.empty()) {
      last_owner_.clear();
      publishOwner("");   // under the lock, like the other owner changes
    }
  }
  const char * who = source.empty() ? "?" : source.c_str();
  if (!was_stopped) {
    RCLCPP_WARN(
      get_logger(), "STOP from '%s': latched, motion refused (make resume, after %.1f s)", who,
      std::chrono::duration<double>(stop_hold_).count());
  } else {
    RCLCPP_INFO(get_logger(), "STOP from '%s': already latched, hold restarted", who);
  }
  if (!dropped.empty()) {
    RCLCPP_INFO(get_logger(), "control: free (STOP, was %s)", dropped.c_str());
  }
}

// Check and clear under state_mutex_: the serial thread may latch a STOP at any time.
void ArmDriver::releaseStop(bool & success, std::string & message)
{
  success = true;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!stopped_) {
      message = "not stopped";
      return;
    }
    const auto left = last_stop_ + stop_hold_ - std::chrono::steady_clock::now();
    if (feedback_lost_) {
      // Released now, the arm would take commands the moment the link comes back
      success = false;
      message = "release refused: no angle feedback from the arm (serial link lost?)";
    } else if (left > std::chrono::steady_clock::duration::zero()) {
      success = false;
      char buf[96];
      std::snprintf(
        buf, sizeof(buf), "release refused: %.1f s left of the hold after the last STOP",
        std::chrono::duration<double>(left).count());
      message = buf;
    } else {
      stopped_ = false;
      publishStopped(false);
    }
  }
  if (!success) {
    RCLCPP_WARN(get_logger(), "%s", message.c_str());
    return;
  }
  message = "stop released (the arm stays still: take the control and send a new command)";
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
}

void ArmDriver::onTakeControl(const TakeControl::Request & req, TakeControl::Response & res)
{
  std::string owner;
  bool changed = false;
  // zero, park and the page's wake up lock the joints before they move; the others do not
  const bool powers_on_first = req.source == "web" || req.source == "script";
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!req.release && (!active_ || stopped_)) {
      // Even force: a STOP holds until a person releases it (ADR-0005)
      res.success = false;
      res.owner = control_.owner();
      res.message = std::string("take control") + (!active_ ? INACTIVE : LATCHED);
    } else if (!req.release && released_ != 0 && !powers_on_first) {
      // Its motion would be refused, and the arm may be in someone's hands
      res.success = false;
      res.owner = control_.owner();
      res.message = std::string("take control refused: ") + JOINTS_FREE;
    } else if (!req.release && piSilent(req.source, std::chrono::steady_clock::now())) {
      // Even force: a client on the Pi that the Jetson does not hear could not stop the arm
      res.success = false;
      res.owner = control_.owner();
      res.message = "take control refused: no heartbeat from the Pi for " +
        std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(heartbeat_timeout_).count()) +
        " ms (is link_heartbeat running? the Pi-Jetson cable?)";
    } else if (req.release) {
      res.success = control_.release(req.source) || control_.owner().empty();
      res.owner = control_.owner();
      res.message = res.success ? "control released" :
        "only the owner (" + control_.owner() + ") can release the control";
    } else {
      const auto r = control_.take(req.source, req.force, std::chrono::steady_clock::now());
      res.success = r.success;
      res.owner = r.owner;
      if (!r.success) {
        res.message = req.source.empty() ? "source must not be empty" :
          "the arm is controlled by " + r.owner;
      } else if (!r.previous.empty() && r.previous != r.owner) {
        // Forced: whatever the previous owner left pending must not run
        pending_joints_.clear();
        pending_all_.reset();
        stop_requested_ = true;
        res.message = "control taken from " + r.previous;
      } else {
        res.message = "control taken";
      }
    }
    owner = control_.owner();
    changed = owner != last_owner_;
    last_owner_ = owner;
    // Under the lock, so the serial thread's idle release cannot publish out of order
    if (changed) {publishOwner(owner);}
  }
  if (changed) {
    RCLCPP_INFO(
      get_logger(), "control: %s (%s)",
      owner.empty() ? "free" : owner.c_str(), res.message.c_str());
  } else if (!res.success && (!active_ || stopped_ || released_ != 0)) {
    // A held stick asks again after every answer while refused
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "take_control from '%s': %s", req.source.c_str(),
      res.message.c_str());
  } else if (!res.success) {
    RCLCPP_WARN(get_logger(), "take_control from '%s': %s", req.source.c_str(),
      res.message.c_str());
  }
}

void ArmDriver::expireControl()
{
  std::string dropped;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    dropped = control_.expireIdle(std::chrono::steady_clock::now(), control_idle_);
    if (!dropped.empty()) {
      last_owner_.clear();
      publishOwner("");
    }
  }
  if (dropped.empty()) {return;}
  RCLCPP_INFO(
    get_logger(), "control: free (%s idle for %.1f s)", dropped.c_str(),
    std::chrono::duration<double>(control_idle_).count());
}

void ArmDriver::onCommand(const ArmCommand & msg)
{
  if (msg.type == ArmCommand::STOP) {
    latchStop(msg.source);   // whoever sends it, owner or not
    return;
  }
  if (msg.type == ArmCommand::HALT) {
    // A routine stop: obeyed from anyone, in any state, and it latches nothing
    std::lock_guard<std::mutex> lock(state_mutex_);
    stop_requested_ = true;
    pending_joints_.clear();
    pending_all_.reset();
    return;
  }
  if (!active_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "motion from '%s'%s", msg.source.c_str(), INACTIVE);
    return;
  }
  if (stopped_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "STOP latched: motion from '%s' ignored (make resume, or call arm/release_stop)",
      msg.source.c_str());
    return;
  }
  if (read_only_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "rest mode: motion ignored (make resume or call arm/set_read_only false)");
    return;
  }
  if (released_ != 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "motion from '%s' ignored: %s", msg.source.c_str(),
      JOINTS_FREE);
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!control_.accepts(msg.source)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "motion from '%s' ignored: control owned by '%s'",
      msg.source.c_str(), control_.owner().c_str());
    return;
  }
  // Before touch() and last_motion_command_: a client streaming bad angles must not keep the
  // lease, nor the watchdog from stopping the arm. The whole command goes, not half of it
  if (!anglesAreFinite(msg)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "motion from '%s' ignored: an angle is not a finite number",
      msg.source.c_str());
    return;
  }
  control_.touch(std::chrono::steady_clock::now());
  switch (msg.type) {
    case ArmCommand::JOINTS:
      for (const auto & t : msg.targets) {
        if (t.joint < 1 || t.joint > 6) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "ignoring target for joint %u", t.joint);
          continue;
        }
        pending_joints_[t.joint] = Target{t.angle_deg, t.speed};
      }
      pending_all_.reset();
      break;
    case ArmCommand::ALL_ANGLES: {
        mycobot::Angles angles{};
        std::copy(msg.angles_deg.begin(), msg.angles_deg.end(), angles.begin());
        pending_all_ = AllTarget{angles, msg.speed};
        pending_joints_.clear();
        break;
      }
    default:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "unknown ArmCommand type %u", msg.type);
      return;
  }
  last_motion_command_ = std::chrono::steady_clock::now();
}

void ArmDriver::onLed(const std_msgs::msg::ColorRGBA & msg)
{
  auto to8 = [](float v) {
      return static_cast<uint8_t>(std::lround(std::clamp(v, 0.0f, 1.0f) * 255.0f));
    };
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_led_ = std::array<uint8_t, 3>{to8(msg.r), to8(msg.g), to8(msg.b)};
}

void ArmDriver::clearPending()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_joints_.clear();
  pending_all_.reset();
  moving_ = false;
}

template<typename F>
void ArmDriver::runSerial(bool & success, std::string & message, const char * what, F action)
{
  try {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    action();
    success = true;
    message = what;
    RCLCPP_INFO(get_logger(), "%s", what);
  } catch (const std::exception & e) {
    success = false;
    message = std::string(what) + " failed: " + e.what();
    RCLCPP_ERROR(get_logger(), "%s", message.c_str());
  }
}

// ---- Serial thread ---------------------------------------------------------

void ArmDriver::serialLoop()
{
  auto next_state = std::chrono::steady_clock::now();
  auto next_temp = next_state;
  // Voltages half a period after the temperatures: two reads in one pass stall the arm ~20 ms.
  const auto temp_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    temp_period_);
  auto next_volt = next_state + temp_period / 2;

  while (running_ && rclcpp::ok()) {
    try {
      const bool sent = serviceCommands();
      const auto now = std::chrono::steady_clock::now();

      // Right after a motion command, or every state period while idle.
      if (sent || now >= next_state) {
        publishAngles();
        checkFeedback();   // after each read, not once per pass: a pass can hold several reads
        next_state = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          state_period_);
      }
      // At most one of the two per pass, the more overdue first: when reads are slow (a silent
      // arm times out) both are always due, and neither may starve the other
      const bool temp_due = now >= next_temp;
      const bool volt_due = now >= next_volt;
      if (volt_due && (!temp_due || next_volt < next_temp)) {
        publishVoltages();
        checkFeedback();
        next_volt = now + temp_period;
      } else if (temp_due) {
        publishTemps();
        checkFeedback();
        next_temp = now + temp_period;
      }
      checkWatchdog();
      checkHeartbeat();
      expireControl();

      if (!sent) {std::this_thread::sleep_for(10ms);}
    } catch (const std::exception & e) {
      // A serial error here is not fatal: log it and keep serving.
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "serial error: %s", e.what());
      std::this_thread::sleep_for(100ms);
    }
    // Outside the try: a port that fails every write never reaches publishAngles
    checkFeedback();
  }
}

bool ArmDriver::serviceCommands()
{
  bool stop = false;
  std::optional<std::array<uint8_t, 3>> led;
  std::optional<AllTarget> all;
  std::optional<std::pair<int, Target>> joint;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::swap(stop, stop_requested_);
    std::swap(led, pending_led_);
    if (pending_all_) {
      std::swap(all, pending_all_);
    } else if (!pending_joints_.empty()) {
      // Round robin, so a client that resends every tick cannot starve a joint
      auto it = pending_joints_.upper_bound(last_joint_);
      if (it == pending_joints_.end()) {it = pending_joints_.begin();}
      joint = *it;
      last_joint_ = it->first;
      pending_joints_.erase(it);
    }
  }

  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (stop) {
    sendStop();
    std::this_thread::sleep_for(command_gap_);
  }
  if (led) {
    mc_->setColor((*led)[0], (*led)[1], (*led)[2]);
    std::this_thread::sleep_for(command_gap_);
  }
  // Checked under serial_mutex_: a target taken before a deactivate never follows its stop
  if (!active_) {return false;}
  // Likewise a target taken before a release: it would lock the joint again
  if (released_ != 0) {return false;}
  if (!all && !joint) {return false;}
  if (all) {
    mc_->sendAngles(all->angles, all->speed);
  } else {
    mc_->sendAngle(joint->first, joint->second.angle, joint->second.speed);
  }
  moving_ = true;
  std::this_thread::sleep_for(command_gap_);
  return true;
}

void ArmDriver::publishAngles()
{
  std::optional<mycobot::Angles> angles;
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    angles = mc_->getAngles(ANGLE_READ_RETRIES, ANGLE_READ_TIMEOUT);
  }
  if (angles) {
    angle_misses_ = 0;
    link_ok_ = true;
  } else if (++angle_misses_ >= 2) {
    link_ok_ = false;
  }
  if (!angles) {
    // No message at all: clients see the state go stale and stop.
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no valid angle feedback");
    return;
  }
  bool recovered;   // valid angles again after a feedback loss
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_feedback_ = std::chrono::steady_clock::now();
    recovered = feedback_lost_;
    feedback_lost_ = false;
    // The latch's stop may have gone into a dead link: send it again now that the arm answers
    if (recovered) {stop_requested_ = true;}
  }
  if (recovered) {
    RCLCPP_WARN(
      get_logger(), "angle feedback is back: stop sent again, STOP still latched (make resume)");
  }
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = now();
  for (size_t i = 0; i < angles->size(); ++i) {
    msg.name.push_back("joint" + std::to_string(i + 1));
    msg.position.push_back((*angles)[i] * DEG_TO_RAD);
  }
  joint_pub_->publish(msg);
}

void ArmDriver::publishTemps()
{
  mycobot::TempReading reading;   // NoReply unless read below
  if (link_ok_) {   // else invalid at once: the arm did not answer the last read
    std::lock_guard<std::mutex> lock(serial_mutex_);
    reading = mc_->getTemps();
    // An implausible reply is still a reply: the link is up, only this reading is wrong
    link_ok_ = reading.status != mycobot::TempRead::NoReply;
  }
  ServoTemperatures msg;
  msg.header.stamp = now();
  msg.valid = reading.ok();
  if (reading.ok()) {
    std::copy(reading.temps.begin(), reading.temps.end(), msg.celsius.begin());
  } else if (reading.status == mycobot::TempRead::Implausible) {
    // No checksum on the reply: one bad byte can read as a hot servo. Raw bytes for the log
    RCLCPP_WARN(
      get_logger(), "implausible temperature reading (each joint must be %d..%d C), "
      "published as invalid; raw bytes: %s", mycobot::TEMP_PLAUSIBLE_MIN_C,
      mycobot::TEMP_PLAUSIBLE_MAX_C, mycobot::hexBytes(reading.raw).c_str());
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "no answer to temperature read");
  }
  temp_pub_->publish(msg);
}

void ArmDriver::publishVoltages()
{
  std::optional<mycobot::ServoVolts> volts;
  if (link_ok_) {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    volts = mc_->getVoltages();
    link_ok_ = volts.has_value();
  }
  ServoVoltages msg;
  msg.header.stamp = now();
  msg.valid = volts.has_value();
  if (volts) {
    std::copy(volts->begin(), volts->end(), msg.volts.begin());
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "no answer to voltage read");
  }
  volt_pub_->publish(msg);
}

void ArmDriver::checkWatchdog()
{
  bool expired = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    expired = moving_ && pending_joints_.empty() && !pending_all_ &&
      std::chrono::steady_clock::now() - last_motion_command_ > command_timeout_;
  }
  if (expired) {
    RCLCPP_WARN(
      get_logger(), "no motion command for %d ms: stopping the arm",
      static_cast<int>(command_timeout_.count()));
    std::lock_guard<std::mutex> lock(serial_mutex_);
    sendStop();
    std::this_thread::sleep_for(command_gap_);
  }
}

bool ArmDriver::piSilent(
  const std::string & source, std::chrono::steady_clock::time_point now) const
{
  if (heartbeat_timeout_ <= std::chrono::steady_clock::duration::zero()) {return false;}
  return (source == "web" || source == "mission") && now - last_heartbeat_ > heartbeat_timeout_;
}

void ArmDriver::checkHeartbeat()
{
  bool expired = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    expired = moving_ && piSilent(control_.owner(), std::chrono::steady_clock::now());
  }
  if (!expired) {return;}
  // Outside the lock: latchStop takes state_mutex_ too. It frees the control, so the owner is
  // empty on the next pass and this does not fire again
  RCLCPP_ERROR(
    get_logger(), "no heartbeat from the Pi for %d ms (link lost?): STOP latched",
    static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(heartbeat_timeout_).count()));
  latchStop("heartbeat");
}

void ArmDriver::checkFeedback()
{
  if (feedback_timeout_ <= std::chrono::steady_clock::duration::zero()) {return;}
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (feedback_lost_ ||
      std::chrono::steady_clock::now() - last_feedback_ <= feedback_timeout_)
    {
      return;
    }
    feedback_lost_ = true;
  }
  RCLCPP_ERROR(
    get_logger(), "no angle feedback for %.1f s (serial link lost?): STOP latched",
    std::chrono::duration<double>(feedback_timeout_).count());
  latchStop("feedback");
}

}  // namespace braco_driver
