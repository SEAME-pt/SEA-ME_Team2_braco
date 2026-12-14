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

// MoveToPoseNode - the mission node (issues #84, #85).
//
//   action  /move_to_pose     braco_interfaces/action/MoveToPose     point to point
//   action  /move_cartesian   braco_interfaces/action/MoveCartesian  straight lines
//   action  /pick_and_place   braco_interfaces/action/PickAndPlace   pick and place, by pose or
//                                                                    by the names of the
//                                                                    workspace file
//   client  /arm/take_control (only with `use_control`, the real arm: ADR-0004)
//   clients /controller_manager/{list_hardware_components, set_hardware_component_state,
//           list_controllers, switch_controller} (only with `use_control`, #101)
//   sub     /arm/stopped (only with `use_control`): a STOP latched in arm_driver while a goal
//           runs stops MoveIt at once, like a cancel, and the goal fails (ADR-0005, #148)
//   gripper gripper:=sim  /gripper_action_controller/gripper_cmd (ParallelGripperCommand)
//           gripper:=real /arm/set_gripper (SetBool), /arm/get_gripper (GetGripper), see
//           ros_gripper.hpp
//
// A goal is planned with MoveIt 2 (group `arm`, link `tcp`) and executed on arm_controller;
// then the tcp is read from TF and the error reported. The steps and their order are in
// mission.cpp and cartesian.cpp (no ROS, unit tested); this node only connects them to
// MoveIt 2, TF and arm_driver. One goal at a time, on either action: another one is rejected
// while the first runs.
//
// A straight-line path comes from computeCartesianPath, then is time-parameterised (TOTG)
// with velocity_scaling / acceleration_scaling, or a goal's own velocity_scaling.
//
// Parameters: group (arm), end_effector (tcp), use_control (false: simulation),
// velocity_scaling / acceleration_scaling (0.1, ADR-0004), max_velocity_scaling (the most a
// MoveToPose or MoveCartesian goal may ask for in its velocity_scaling, also its acceleration
// scaling; 0.7, never under velocity_scaling, which is also the least a goal runs at),
// planning_time_s (5.0),
// elbow_max_deg (20: joint3 at most this along point-to-point plans, MotionConfig),
// position_tolerance_m (0.005), orientation_tolerance_deg (2.0), settle_s (0.5),
// tf_timeout_s (1.0), eef_step_m (0.005: the default of a MoveCartesian goal and the lines of
// pick and place), approach_height_m (0.05: the default of a PickAndPlace goal),
// gripper (sim | real, anything else: the node does not start), gripper_joint
// (gripper_controller), gripper_open_position (0.15) / gripper_closed_position (-0.74, rad, sim),
// gripper_held_margin_rad (0.05, sim: the grasp check), gripper_timeout_s (15.0),
// gripper_settle_s (1.5, real), gripper_empty_value (10) / gripper_open_value (90, real: the
// grasp check), workspace_file (empty: a PickAndPlace goal by name is refused;
// a file that does not load: the node does not start, see workspace.hpp).
//
// A PickAndPlace goal by name: the spots come from the workspace file in its frame (TF brings
// them to the planning frame), raised by the object's grasp height; the object also gives the
// gripper openings and a velocity cap for the goal. An unknown name, a name and a pose for the
// same end, or a spot out of reach is refused (stage `goal`) before anything moves.
//
// In a library, so tests can run it in-process; src/move_to_pose.cpp only holds main().
// MoveIt 2 is behind MotionGroup: tests pass a fake through the factory.

#ifndef BRACO_MISSION__MOVE_TO_POSE_NODE_HPP_
#define BRACO_MISSION__MOVE_TO_POSE_NODE_HPP_

#include <optional>   // cpplint takes it for a C header: it must come first

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "braco_interfaces/action/move_cartesian.hpp"
#include "braco_interfaces/action/move_to_pose.hpp"
#include "braco_interfaces/action/pick_and_place.hpp"
#include "braco_interfaces/srv/take_control.hpp"
#include "braco_mission/cartesian.hpp"
#include "braco_mission/mission.hpp"
#include "braco_mission/motion_group.hpp"
#include "braco_mission/pick_and_place.hpp"
#include "braco_mission/ros_gripper.hpp"
#include "braco_mission/workspace.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace braco_mission
{

class MoveToPoseNode : public rclcpp::Node, public CartesianBackend
{
public:
  using MoveToPose = braco_interfaces::action::MoveToPose;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MoveToPose>;
  using MoveCartesian = braco_interfaces::action::MoveCartesian;
  using CartesianGoalHandle = rclcpp_action::ServerGoalHandle<MoveCartesian>;
  using PickAndPlace = braco_interfaces::action::PickAndPlace;
  using PickGoalHandle = rclcpp_action::ServerGoalHandle<PickAndPlace>;
  using TakeControl = braco_interfaces::srv::TakeControl;
  using ListHardware = controller_manager_msgs::srv::ListHardwareComponents;
  using SetHardwareState = controller_manager_msgs::srv::SetHardwareComponentState;
  using ListControllers = controller_manager_msgs::srv::ListControllers;
  using SwitchController = controller_manager_msgs::srv::SwitchController;
  // Builds the MotionGroup in start(); empty: MoveItMotionGroup.
  using MotionGroupFactory = std::function<std::unique_ptr<MotionGroup>(
        const rclcpp::Node::SharedPtr &, const MotionConfig &)>;

  explicit MoveToPoseNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions(),
    MotionGroupFactory make_motion_group = nullptr);

  // MoveGroupInterface needs the node spinning (it waits for the robot state): call it from
  // main once the executor runs.
  void start();

  // MoveGroupInterface holds this node (shared_from_this), so neither would ever be destroyed:
  // they would outlive main and class_loader would unload the kinematics plugin under a live
  // robot model (segfault on Ctrl+C). Break the cycle once the executor has stopped.
  void stop();

  // ---- ArmBackend ----------------------------------------------------------------------

  bool take_control(std::string & message) override;
  void release_control() override;
  bool ensure_active(std::string & message) override;
  bool plan(const Pose & goal, bool position_only, std::string & message) override;
  bool execute(std::string & message) override;
  std::optional<Pose> measure() override;
  void report(const std::string & stage) override;

  // ---- CartesianBackend ----------------------------------------------------------------

  CartesianPlan plan_cartesian(
    const std::vector<Pose> & waypoints, double eef_step, std::string & message) override;

private:
  rclcpp_action::GoalResponse accept();
  rclcpp_action::CancelResponse cancel();
  // /arm/stopped: a STOP latched while a goal runs stops the arm's trajectory
  void on_stopped(bool latched);

  // Ends a goal of any action: a cancel or a STOP stops the arm, so the steps report a failed
  // execution; with `say_why`, the message starts with why it stopped (pick and place says it
  // itself, at the stage it stopped).
  template<typename Handle, typename Result>
  void finish(
    const std::shared_ptr<Handle> & goal, const std::shared_ptr<Result> & result,
    bool say_why = true);

  void run_cartesian(const std::shared_ptr<CartesianGoalHandle> & goal);
  void run_pick_and_place(const std::shared_ptr<PickGoalHandle> & goal);
  void run(const std::shared_ptr<GoalHandle> & goal);

  // The goal in the planning frame. An empty frame_id means the planning frame already.
  std::optional<Pose> in_planning_frame(
    const geometry_msgs::msg::PoseStamped & target, std::string & message);
  // One end of a PickAndPlace goal (`which`: pick or place) in the planning frame: spot `spot`
  // of the workspace when it is named, `pose` otherwise. Nothing: `message` says why.
  std::optional<Pose> pick_place_end(
    const char * which, const std::string & spot, const geometry_msgs::msg::PoseStamped & pose,
    const ObjectSpec & object, double approach_height_m, std::string & message);

  TakeControl::Response::SharedPtr call_take_control(bool release);

  // One call to a controller manager service; nothing if it did not answer
  template<typename Srv>
  typename Srv::Response::SharedPtr call(
    rclcpp::Client<Srv> & client, const typename Srv::Request::SharedPtr & request);
  // braco_hardware active; from inactive this runs only its on_activate (no new configure)
  bool hardware_active(std::string & message);
  // arm_controller active (STRICT: fails instead of skipping it)
  bool controller_active(std::string & message);

  MotionConfig motion_config_;
  Settings settings_;
  double settle_s_ = 0.5;
  double tf_timeout_s_ = 1.0;
  double eef_step_m_ = 0.005;
  double approach_height_m_ = 0.05;
  GripperConfig gripper_config_;
  std::optional<Workspace> workspace_;   // workspace_file; none: goals by name are refused

  MotionGroupFactory make_motion_group_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Client<TakeControl>::SharedPtr control_client_;
  rclcpp::Client<ListHardware>::SharedPtr list_hardware_client_;
  rclcpp::Client<SetHardwareState>::SharedPtr set_hardware_client_;
  rclcpp::Client<ListControllers>::SharedPtr list_controllers_client_;
  rclcpp::Client<SwitchController>::SharedPtr switch_client_;
  std::unique_ptr<MotionGroup> motion_group_;
  std::unique_ptr<GripperBackend> gripper_;
  rclcpp_action::Server<MoveToPose>::SharedPtr server_;
  rclcpp_action::Server<MoveCartesian>::SharedPtr cartesian_server_;
  rclcpp_action::Server<PickAndPlace>::SharedPtr pick_server_;
  // Feedback of the goal that runs (one at a time: busy_); set and used on its thread
  std::function<void(const std::string &)> feedback_;
  std::atomic<bool> busy_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stopped_sub_;
  std::atomic<bool> stopped_{false};      // arm/stopped: STOP latched in arm_driver (ADR-0005)
  std::atomic<bool> stop_in_goal_{false};   // a STOP came while the goal ran
  // A cancel came while the goal ran. Set before cancel() stops the arm: rclcpp_action marks
  // the goal canceling only after cancel() returns, and the goal's thread can see the stopped
  // move end in between, with is_canceling() still false.
  std::atomic<bool> cancel_in_goal_{false};
};

}  // namespace braco_mission

#endif  // BRACO_MISSION__MOVE_TO_POSE_NODE_HPP_
