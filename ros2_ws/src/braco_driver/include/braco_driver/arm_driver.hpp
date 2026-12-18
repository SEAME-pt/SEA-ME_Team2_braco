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

// ArmDriver - the only process that talks to the myCobot 280 serial port.
//
// Every other node (temperature monitor, joystick teleop, later the automatic
// mode) goes through the topics and services below, so they can run, stop and
// crash independently while the port has a single owner.
//
//   pub  /joint_states               sensor_msgs/JointState (radians)
//   pub  /arm/servo_temperatures     braco_interfaces/ServoTemperatures
//   pub  /arm/servo_voltages         braco_interfaces/ServoVoltages
//   sub  /arm/command                braco_interfaces/ArmCommand (latest wins)
//   sub  /arm/led                    std_msgs/ColorRGBA (0..1 per channel)
//   srv  /arm/power_on               std_srvs/Trigger
//   srv  /arm/release_servos         std_srvs/Trigger
//   srv  /arm/release_joint          braco_interfaces/ReleaseJoint (free or lock one joint)
//   pub  /arm/released_joints        braco_interfaces/ReleasedJoints (latched)
//   srv  /arm/set_gripper            std_srvs/SetBool (true = close)
//   srv  /arm/get_gripper            braco_interfaces/GetGripper (0 closed .. 100 open)
//   srv  /arm/set_read_only          std_srvs/SetBool (true = rest mode)
//   pub  /arm/read_only              std_msgs/Bool (latched)
//   srv  /arm/take_control           braco_interfaces/TakeControl
//   pub  /arm/control_owner          std_msgs/String (latched, "" = free)
//   srv  /arm/release_stop           std_srvs/Trigger (make resume)
//   pub  /arm/stopped                std_msgs/Bool (latched)
//
// Control owner (docs/decisions/ADR-0002-unique-control.md): the web page, the joystick,
// zero/park and the mission never move the arm at the same time. Motion is obeyed
// only from the ArmCommand.source that holds the control (ControlLease); STOP and HALT
// always pass, whoever sends them. The owner takes it with /arm/take_control (force takes
// it from another owner and drops that owner's pending motion) and loses it after
// control_idle_s without motion. power_on, set_gripper and release_servos carry no
// source: clients call them only while they own the control.
//
// Released joints: release_servos frees every joint, release_joint one of them while the others
// hold. Both are refused while the arm moves and while mission holds the control. A motion command
// or a stop locks a free joint again (measured, docs/hardware/protocol_commands.md), in the hand of
// whoever holds it. So while any joint is free, motion is refused and only web and script can
// take the control: they power the arm on before they move it. power_on locks every joint,
// release_joint one; any stop sent to the arm locks them too.
//
// Rest mode (read_only): motion, gripper and power_on are refused, but the
// serial loop keeps publishing angles and temperatures, so the arm can cool
// down under watch. park enters it; set_read_only false (or make resume) leaves it.
//
// STOP latch (docs/decisions/ADR-0005-stop-latch.md): there is no hardwired e-stop, so a
// STOP from anyone stops the arm, drops pending motion, frees the control and latches.
// While latched, motion, take_control (even force), power_on, set_gripper,
// release_servos (the arm would drop) and set_read_only false are refused, whoever asks.
// Only /arm/release_stop clears it, and only stop_hold_s after the last STOP; another
// STOP restarts that hold. The release moves nothing: the control stays free and a
// client must take it and send a new command. Routine stops (stick released, a move
// that timed out) send HALT instead: the arm stops, nothing latches.
//
// One serial thread does all the work, in this order on every pass:
//   1. a requested stop (drops everything pending)
//   2. one pending motion command, then command_gap_ms (25 by default)
//   3. read the angles and publish /joint_states: right after a motion command, or at
//      state_rate_hz while idle
//   4. every temp_period_s read the servo temperatures, and half a period later the voltages
//      (never both in one pass: that stalled the loop ~20 ms during a trajectory)
//   5. watchdog: no new motion command for command_timeout_ms after the arm was
//      told to move -> stop once. Together with the step-ahead targets of the
//      teleop node this bounds how far the arm coasts if a client dies.
// The driver never powers the arm on or moves it by itself.
//
// The services write to the port between two steps of that loop. get_gripper is one read, on
// demand, never polled; it moves nothing, so it also works in rest mode, with a STOP latched
// and while inactive.
//
// Lifecycle (#95): configure opens the port and starts monitoring; only an active driver
// moves. While inactive, motion, take_control, power_on, set_gripper, release_servos and
// set_read_only false are refused; STOP, HALT, LED, rest on and release_stop still work.
// Deactivate is a STOP.

#ifndef BRACO_DRIVER__ARM_DRIVER_HPP_
#define BRACO_DRIVER__ARM_DRIVER_HPP_

#include <optional>   // cpplint takes it for a C header: it must come first

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "braco_driver/control.hpp"
#include "braco_interfaces/msg/arm_command.hpp"
#include "braco_interfaces/msg/released_joints.hpp"
#include "braco_interfaces/msg/servo_temperatures.hpp"
#include "braco_interfaces/msg/servo_voltages.hpp"
#include "braco_interfaces/srv/get_gripper.hpp"
#include "braco_interfaces/srv/release_joint.hpp"
#include "braco_interfaces/srv/take_control.hpp"
#include "mycobot.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace braco_driver
{

// A lifecycle node (#95). Its publishers are plain, not lifecycle: monitoring never stops.
class ArmDriver : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  // Declares the parameters only
  explicit ArmDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ArmDriver() override;

  // Opens the port (FAILURE if it cannot), creates the interfaces, starts the serial thread
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  // Allows motion. A latched STOP stays latched (ADR-0005)
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  // A STOP (latched): stops the arm before returning. Monitoring goes on
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  // Stops monitoring and closes the port. A STOP latch survives it
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  // Deactivate and cleanup, as far as the current state needs
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  // Stops the arm, closes the port: back to unconfigured
  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

private:
  using ArmCommand = braco_interfaces::msg::ArmCommand;
  using ServoTemperatures = braco_interfaces::msg::ServoTemperatures;
  using ServoVoltages = braco_interfaces::msg::ServoVoltages;
  using GetGripper = braco_interfaces::srv::GetGripper;
  using ReleaseJoint = braco_interfaces::srv::ReleaseJoint;
  using ReleasedJoints = braco_interfaces::msg::ReleasedJoints;
  using TakeControl = braco_interfaces::srv::TakeControl;

  struct Target
  {
    double angle;
    int speed;
  };

  struct AllTarget
  {
    mycobot::Angles angles;
    int speed;
  };

  // A plain rclcpp::Publisher: LifecycleNode::create_publisher would make a lifecycle one
  template<typename T>
  typename rclcpp::Publisher<T>::SharedPtr plainPublisher(
    const std::string & topic, const rclcpp::QoS & qos)
  {
    return rclcpp::create_publisher<T>(*this, topic, qos);
  }

  // ---- Callbacks (executor thread): only record what was asked -------------

  // Rest mode: only monitoring. Entering it drops whatever motion was pending.
  void setReadOnly(bool on);
  // True (and the response filled in) when the STOP latch or rest mode refuses `what`.
  bool refuseInRest(bool & success, std::string & message, const char * what);
  // True (and the response filled in) when the inactive state or the STOP latch refuses `what`.
  bool refuseWhileStopped(bool & success, std::string & message, const char * what);
  // True (and the response filled in) when a release is refused: STOP latched, inactive, mission
  // in control, or the arm moving (a motion or stop sent after the release would lock it again).
  bool refuseRelease(bool & success, std::string & message, const char * what);
  void onReleaseJoint(const ReleaseJoint::Request & req, ReleaseJoint::Response & res);
  // Records which joints are free (bit 0 = J1) and publishes a change. With serial_mutex_ held,
  // right after the command that freed or locked them, so serviceCommands never sees an old value.
  void setReleased(uint8_t joints);
  void publishReleased();
  // A STOP from anyone: stop, drop pending motion, free the control, latch.
  void latchStop(const std::string & source);
  void releaseStop(bool & success, std::string & message);
  void publishStopped(bool on);
  void publishOwner(const std::string & owner);
  void onTakeControl(const TakeControl::Request & req, TakeControl::Response & res);
  // The serial thread: free the control after control_idle_s without motion.
  void expireControl();
  void onCommand(const ArmCommand & msg);
  void onLed(const std_msgs::msg::ColorRGBA & msg);
  void clearPending();
  // Run one serial action for a service and fill its response.
  template<typename F>
  void runSerial(bool & success, std::string & message, const char * what, F action);

  void stopSerialThread();
  // The stop frame, with serial_mutex_ held. It also locks the released joints
  void sendStop();
  // Sends a stop now, if the port is open; logs a failure
  void stopArm();

  // ---- Serial thread -------------------------------------------------------

  void serialLoop();
  // Stop, LED and at most one motion command. True if a motion command was sent.
  bool serviceCommands();
  void publishAngles();
  void publishTemps();
  void publishVoltages();
  void checkWatchdog();
  // The arm moves for web or mission (they run on the Pi) and no arm/heartbeat came for
  // heartbeat_timeout_ms: the link to the Pi is taken as lost and a STOP latches
  void checkHeartbeat();
  // Under state_mutex_: `source` runs on the Pi (web, mission) and no arm/heartbeat came for
  // heartbeat_timeout_ms. False while the check is off (0). take_control refuses such a client
  // and checkHeartbeat latches a STOP while it moves the arm
  bool piSilent(const std::string & source, std::chrono::steady_clock::time_point now) const;
  // No valid angles for feedback_timeout_s: the serial link is taken as lost and a STOP latches.
  // Runs on every pass of the serial loop, also after a serial error
  void checkFeedback();

  std::unique_ptr<mycobot::MyCobot280> mc_;
  std::mutex serial_mutex_;   // every mc_ call
  std::mutex state_mutex_;    // everything below that callbacks write
  std::thread serial_thread_;
  std::atomic<bool> running_{true};
  std::atomic<bool> active_{false};    // lifecycle state active: motion allowed
  std::atomic<bool> read_only_{false};
  std::atomic<bool> stopped_{false};   // STOP latch; written under state_mutex_ (ADR-0005)

  std::atomic<uint8_t> released_{0};   // free joints, bit 0 = J1; written by setReleased()

  bool stop_requested_ = false;
  std::map<int, Target> pending_joints_;
  std::optional<AllTarget> pending_all_;
  std::optional<std::array<uint8_t, 3>> pending_led_;
  int last_joint_ = 0;
  std::chrono::steady_clock::time_point last_motion_command_{};
  std::atomic<bool> moving_{false};

  std::chrono::duration<double> state_period_{};
  std::chrono::duration<double> temp_period_{};
  std::chrono::milliseconds command_timeout_{};
  std::chrono::milliseconds command_gap_{};   // pause after each serial command
  std::chrono::steady_clock::duration control_idle_{};
  std::chrono::steady_clock::duration stop_hold_{};   // release refused this long after a STOP
  std::chrono::steady_clock::time_point last_stop_{};  // the last STOP while latched
  std::chrono::steady_clock::duration feedback_timeout_{};   // 0: feedback loss is not checked
  std::chrono::steady_clock::time_point last_feedback_{};    // last valid angles (state_mutex_)
  bool feedback_lost_ = false;   // under state_mutex_: release_stop is refused while it holds
  std::chrono::steady_clock::duration heartbeat_timeout_{};   // 0: the Pi link is not checked
  std::chrono::steady_clock::time_point last_heartbeat_{};    // last arm/heartbeat (state_mutex_)
  // Serial thread only: false after two angle reads in a row or one temperature/voltage read the
  // arm did not answer, true again with valid angles. While false, temperatures and voltages are
  // published invalid without a read: on a dead link each read waits ~2 s for its timeout, which
  // would delay the feedback check. One missed angle reply is normal: it keeps reading
  bool link_ok_ = true;
  int angle_misses_ = 0;   // angle reads in a row without a valid reply
  int gripper_speed_ = 50;

  ControlLease control_;      // under state_mutex_
  std::string last_owner_;    // last value published on arm/control_owner

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<ServoTemperatures>::SharedPtr temp_pub_;
  rclcpp::Publisher<ServoVoltages>::SharedPtr volt_pub_;
  rclcpp::Subscription<ArmCommand>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::ColorRGBA>::SharedPtr led_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr power_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_srv_;
  rclcpp::Service<ReleaseJoint>::SharedPtr release_joint_srv_;
  rclcpp::Publisher<ReleasedJoints>::SharedPtr released_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr gripper_srv_;
  rclcpp::Service<GetGripper>::SharedPtr get_gripper_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr read_only_srv_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr read_only_pub_;
  rclcpp::Service<TakeControl>::SharedPtr take_control_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr owner_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_stop_srv_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stopped_pub_;
};

}  // namespace braco_driver

#endif  // BRACO_DRIVER__ARM_DRIVER_HPP_
