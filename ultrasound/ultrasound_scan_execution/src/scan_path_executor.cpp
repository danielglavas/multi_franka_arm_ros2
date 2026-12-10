// Copyright 2026 Daniel Glavas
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

// Node scan_path_executor: takes a list of probe_tip poses, plans a motion in up to three parts,
// checks the plan, and moves the robot ONLY when a person calls /scan/execute:
//
//   current state --(1: joint target "ready")--> ready
//                 --(2: joint target = IK of pose 0, seeded from ready)--> pose 0
//                 --(3: Cartesian path)--> poses 1..N-1
//
// Part 1 is skipped when the robot is already at "ready". Going through "ready" and seeding the
// IK from it makes every scan reach pose 0 in the same arm configuration (the Panda has 7 joints
// for a 6-DOF pose, so a plain pose target could end in any of many configurations).
//
//   /scan/path_poses (geometry_msgs/PoseArray, subscribed)  the poses, frame panda_link0
//   /scan/plan       (std_srvs/Trigger)  plan and show the path in RViz; never moves the robot
//   /scan/execute    (std_srvs/Trigger)  execute the last successful plan
//   /scan/abort      (std_srvs/Trigger)  stop the motion
//   /display_planned_path (moveit_msgs/DisplayTrajectory, published)  what RViz shows
//
// The rules about when planning and execution are allowed live in ScanPlanGate; the pure checks
// (pose list, unreached pose, joint velocity guard, parameters) live in scan_path_checks.hpp.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "Eigen/Geometry"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/robot_state/conversions.h"
#include "moveit/robot_state/robot_state.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/utils/moveit_error_code.h"
#include "moveit_msgs/msg/display_trajectory.hpp"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "moveit_msgs/msg/robot_state.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "ultrasound_scan_execution/path_fraction_check.hpp"
#include "ultrasound_scan_execution/scan_path_checks.hpp"
#include "ultrasound_scan_execution/scan_plan_gate.hpp"

namespace
{

using moveit::planning_interface::MoveGroupInterface;
using Trigger = std_srvs::srv::Trigger;

/// Names of the topics and services of this node (from ARCHITECTURE.md section 5).
constexpr char kPathPosesTopic[] = "/scan/path_poses";
constexpr char kPlanService[] = "/scan/plan";
constexpr char kExecuteService[] = "/scan/execute";
constexpr char kAbortService[] = "/scan/abort";
constexpr char kDisplayPlannedPathTopic[] = "/display_planned_path";

/// The planning group must end at this link; the group tip is the ultrasound probe's tip.
constexpr char kExpectedEndEffectorLink[] = "probe_tip";

/// Names of the three parts of a plan (used in messages and to find a part again).
constexpr char kMoveToReadyPartName[] = "move to ready";
constexpr char kApproachPartName[] = "approach";
constexpr char kCartesianPartName[] = "Cartesian path";

/// Number of executor threads (see the comment where the executor is created).
constexpr std::size_t kExecutorThreadCount = 4;

/// Exit codes of the process.
constexpr int kExitSuccess = 0;
constexpr int kExitFailure = 1;

/// Return a position as text "(x, y, z)" in metres with 3 decimals.
std::string position_to_text(const geometry_msgs::msg::Pose & pose)
{
  char buffer[96];
  std::snprintf(
    buffer, sizeof(buffer), "(%.3f, %.3f, %.3f)", pose.position.x, pose.position.y,
    pose.position.z);
  return buffer;
}

/// Return a MoveIt error code as text, for example "PLANNING_FAILED".
std::string error_code_to_text(const moveit_msgs::msg::MoveItErrorCodes & error_code)
{
  return moveit::core::error_code_to_string(moveit::core::MoveItErrorCode(error_code));
}

/// Return the duration in seconds of a timed trajectory (time of its last point; 0 if no points).
double trajectory_duration_s(const moveit_msgs::msg::RobotTrajectory & trajectory)
{
  if (trajectory.joint_trajectory.points.empty()) {
    return 0.0;
  }
  const auto & last_time = trajectory.joint_trajectory.points.back().time_from_start;
  return static_cast<double>(last_time.sec) + 1e-9 * static_cast<double>(last_time.nanosec);
}

/// Return a number with one decimal, for the "x.y %" and "x.y s" parts of messages.
std::string one_decimal(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.1f", value);
  return buffer;
}

/// Return a number with three decimals (for radians in messages).
std::string three_decimals(double value)
{
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.3f", value);
  return buffer;
}

/// Puts the MoveGroupInterface start state back to "current robot state" when it goes out of
/// scope, so planning from the end of an earlier part (ready, approach) never leaves its
/// artificial start state behind, whatever way the function is left. It covers parts 1 to 3.
class StartStateResetter
{
public:
  /// Remember the interface to reset; it must outlive this object.
  explicit StartStateResetter(MoveGroupInterface & move_group)
  : move_group_(move_group) {}

  StartStateResetter(const StartStateResetter &) = delete;
  StartStateResetter & operator=(const StartStateResetter &) = delete;

  /// Reset the start state to the current robot state.
  ~StartStateResetter() {move_group_.setStartStateToCurrentState();}

private:
  MoveGroupInterface & move_group_;
};

/// One timed trajectory of a plan with its name (kMoveToReadyPartName, kApproachPartName or
/// kCartesianPartName).
struct PlannedPart
{
  std::string name;
  moveit_msgs::msg::RobotTrajectory trajectory;
};

/// All parts of one successful plan, plus what is needed to show and report it.
struct PlannedScan
{
  moveit_msgs::msg::RobotState start_state;   ///< robot state at planning time
  /// Parts in execution order: "move to ready" (only if not skipped), "approach", "Cartesian path".
  std::vector<PlannedPart> parts;
  double cartesian_fraction = 0.0;            ///< MoveIt's achieved fraction, [0, 1]
  double ik_distance_from_ready_rad = 0.0;    ///< largest joint difference, IK of pose 0 vs ready
};

/// Return the state at the end of a timed trajectory. `reference_state` supplies the joints that
/// the trajectory does not contain. Throws std::runtime_error if the trajectory has no points.
moveit::core::RobotState last_state_of_trajectory(
  const moveit::core::RobotModelConstPtr & robot_model, const std::string & planning_group,
  const moveit::core::RobotState & reference_state,
  const moveit_msgs::msg::RobotTrajectory & trajectory_message)
{
  robot_trajectory::RobotTrajectory trajectory(robot_model, planning_group);
  trajectory.setRobotTrajectoryMsg(reference_state, trajectory_message);
  if (trajectory.getWayPointCount() == 0) {
    throw std::runtime_error("a trajectory of MoveIt has no points");
  }
  return trajectory.getLastWayPoint();
}

/// Return the duration of the part called `part_name` as text "x.y s", or "skipped" if the plan
/// has no such part.
std::string part_duration_text(const PlannedScan & planned_scan, const std::string & part_name)
{
  for (const PlannedPart & part : planned_scan.parts) {
    if (part.name == part_name) {
      return one_decimal(trajectory_duration_s(part.trajectory)) + " s";
    }
  }
  return "skipped";
}

/// The node. Construct it, add it to an executor that is already spinning, then call start().
class ScanPathExecutor : public rclcpp::Node
{
public:
  /// Declare the parameters and check them. Throws std::invalid_argument (message says which
  /// parameter is wrong) so main can log it and exit with code 1.
  ScanPathExecutor()
  : rclcpp::Node("scan_path_executor")
  {
    planning_group_ = declare_parameter<std::string>("planning_group", "panda_probe");
    pose_frame_ = declare_parameter<std::string>("pose_frame", "panda_link0");
    parameters_.minimum_path_fraction = declare_parameter<double>("minimum_path_fraction", 1.0);
    parameters_.cartesian_step_m = declare_parameter<double>("cartesian_step_m", 0.005);
    parameters_.jump_threshold = declare_parameter<double>("jump_threshold", 5.0);
    parameters_.max_velocity_scaling = declare_parameter<double>("max_velocity_scaling", 0.1);
    parameters_.max_acceleration_scaling =
      declare_parameter<double>("max_acceleration_scaling", 0.1);
    parameters_.velocity_guard_margin = declare_parameter<double>("velocity_guard_margin", 0.05);
    parameters_.planning_time_s = declare_parameter<double>("planning_time_s", 5.0);
    parameters_.current_state_timeout_s =
      declare_parameter<double>("current_state_timeout_s", 5.0);
    ready_state_name_ = declare_parameter<std::string>("ready_state_name", "ready");
    parameters_.ready_tolerance_rad = declare_parameter<double>("ready_tolerance_rad", 0.01);
    parameters_.ik_timeout_s = declare_parameter<double>("ik_timeout_s", 0.5);

    if (planning_group_.empty()) {
      throw std::invalid_argument("parameter planning_group must not be empty");
    }
    if (pose_frame_.empty()) {
      throw std::invalid_argument("parameter pose_frame must not be empty");
    }
    if (ready_state_name_.empty()) {
      throw std::invalid_argument("parameter ready_state_name must not be empty");
    }
    ultrasound_scan_execution::validate_executor_parameters(parameters_);

    // Three callback groups:
    //  - poses_and_plan_group_ (mutually exclusive): pose subscription and /scan/plan. They stay
    //    together so the pose list can never change while a plan is being made.
    //  - execute_group_ (REENTRANT): /scan/execute alone. It blocks inside MoveIt's execute() for
    //    the whole motion. A mutually exclusive group runs one callback at a time, so a second
    //    /scan/execute would wait silently in the queue until the motion ended. In a reentrant
    //    group a second request runs at once on another executor thread and ScanPlanGate refuses
    //    it ("a motion is already running"). Two requests can never both start: the gate check
    //    and on_execution_started() happen in one mutex lock.
    //  - abort_group_ (mutually exclusive): /scan/abort alone, so a stop is answered during the
    //    motion as well.
    // Because these groups can run at the same time, ScanPlanGate also has a "planning" state:
    // MoveGroupInterface is not thread-safe, so planning and execution must never overlap.
    // The default callback group of the node is left for MoveGroupInterface (its action and
    // service replies), which a blocked execute() must not stop either. The multi-threaded
    // executor in main has enough threads for this (only one thread is blocked in execute()).
    poses_and_plan_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    execute_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    abort_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }

  /// Create the MoveGroupInterface, check the planning group, and only then open the topic and
  /// services. Call it after the node was added to a spinning executor.
  /// Returns false (after logging an error) if the node cannot work.
  bool start()
  {
    move_group_ = std::make_unique<MoveGroupInterface>(shared_from_this(), planning_group_);
    move_group_->setPoseReferenceFrame(pose_frame_);
    move_group_->setMaxVelocityScalingFactor(parameters_.max_velocity_scaling);
    move_group_->setMaxAccelerationScalingFactor(parameters_.max_acceleration_scaling);
    move_group_->setPlanningTime(parameters_.planning_time_s);
    // setEndEffectorLink is not called: the group tip is probe_tip.

    const std::string end_effector_link = move_group_->getEndEffectorLink();
    RCLCPP_INFO(
      get_logger(), "Planning group %s ends at link %s", planning_group_.c_str(),
      end_effector_link.c_str());
    if (end_effector_link != kExpectedEndEffectorLink) {
      RCLCPP_ERROR(
        get_logger(), "The end effector link of group %s is '%s' but '%s' is required",
        planning_group_.c_str(), end_effector_link.c_str(), kExpectedEndEffectorLink);
      return false;
    }

    // Joint velocity limits (rad/s) from the URDF, for the velocity guard.
    robot_model_ = move_group_->getRobotModel();
    joint_group_ = robot_model_->getJointModelGroup(planning_group_);
    if (joint_group_ == nullptr) {
      RCLCPP_ERROR(get_logger(), "Robot model has no group %s", planning_group_.c_str());
      return false;
    }
    // Variable names of the group in the order used by copyJointGroupPositions() and by
    // setJointValueTarget(std::vector<double>): the order of all joint value vectors below.
    group_variable_names_ = joint_group_->getVariableNames();
    for (const auto * joint_model : joint_group_->getActiveJointModels()) {
      for (const std::string & variable_name : joint_model->getVariableNames()) {
        const auto & bounds = joint_model->getVariableBounds(variable_name);
        if (bounds.velocity_bounded_) {
          max_velocity_rad_s_[variable_name] = bounds.max_velocity_;
        }
      }
    }

    display_publisher_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      kDisplayPlannedPathTopic, 10);

    rclcpp::SubscriptionOptions pose_subscription_options;
    pose_subscription_options.callback_group = poses_and_plan_group_;
    // QoS(1): reliable, keep last 1, volatile; only the newest pose list matters.
    path_poses_subscription_ = create_subscription<geometry_msgs::msg::PoseArray>(
      kPathPosesTopic, rclcpp::QoS(1),
      [this](const geometry_msgs::msg::PoseArray::SharedPtr message) {
        handle_new_poses(*message);
      },
      pose_subscription_options);
    plan_service_ = create_service<Trigger>(
      kPlanService,
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response)
      {handle_plan_request(response);},
      rmw_qos_profile_services_default, poses_and_plan_group_);
    execute_service_ = create_service<Trigger>(
      kExecuteService,
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response)
      {handle_execute_request(response);},
      rmw_qos_profile_services_default, execute_group_);
    abort_service_ = create_service<Trigger>(
      kAbortService,
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response)
      {handle_abort_request(response);},
      rmw_qos_profile_services_default, abort_group_);

    RCLCPP_INFO(
      get_logger(),
      "scan_path_executor ready: group %s, topic %s, services %s %s %s, display topic %s, "
      "velocity scaling %.2f, acceleration scaling %.2f, ready state '%s'. "
      "The robot moves only on %s.",
      planning_group_.c_str(), kPathPosesTopic, kPlanService, kExecuteService, kAbortService,
      kDisplayPlannedPathTopic, parameters_.max_velocity_scaling,
      parameters_.max_acceleration_scaling, ready_state_name_.c_str(), kExecuteService);
    return true;
  }

private:
  /// Store a new pose list if it is valid; an invalid list is ignored (old poses and plan stay).
  void handle_new_poses(const geometry_msgs::msg::PoseArray & message)
  {
    try {
      ultrasound_scan_execution::validate_path_poses(message, pose_frame_);
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN(
        get_logger(), "Ignoring the received poses (previous poses and plan are kept): %s",
        error.what());
      return;
    }
    bool motion_running = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      poses_ = message.poses;
      gate_.on_new_poses();
      motion_running = gate_.is_executing();
    }
    RCLCPP_INFO(get_logger(), "received %zu poses", message.poses.size());
    if (motion_running) {
      RCLCPP_INFO(
        get_logger(), "A motion is running: it continues, only the stored plan was dropped.");
    }
  }

  /// /scan/plan: plan only, never moves the robot. Refusals and results are in the response.
  void handle_plan_request(const std::shared_ptr<Trigger::Response> & response)
  {
    std::vector<geometry_msgs::msg::Pose> poses;
    std::string refusal_reason;
    {
      // Check and start in the same lock, so no /scan/execute can slip in between.
      std::lock_guard<std::mutex> lock(mutex_);
      refusal_reason = gate_.plan_refusal_reason();
      if (refusal_reason.empty()) {
        poses = poses_;
        gate_.on_planning_started();
      }
    }
    if (!refusal_reason.empty()) {
      // A motion runs or a plan is being made: this refusal must not touch the gate (the running
      // plan's state stays as it is), so on_plan_failed() is NOT called.
      refuse_without_changing_gate(response, refusal_reason);
      return;
    }

    // From here on the gate is in the planning state. Every way out ends it: on_plan_failed()
    // in refuse_plan() (refusal or exception) or on_plan_succeeded() below.
    PlannedScan planned_scan;
    std::string failure_message;
    try {
      failure_message = plan_scan_path(poses, planned_scan);
      if (failure_message.empty()) {
        // Shown before the gate allows execution: after on_plan_succeeded() a /scan/execute may
        // start in another thread, and MoveGroupInterface must not be used by two threads.
        publish_display_trajectory(planned_scan);
      }
    } catch (const std::exception & error) {
      failure_message = std::string("planning stopped by an error: ") + error.what();
    }
    if (!failure_message.empty()) {
      refuse_plan(response, failure_message);
      return;
    }

    // All checks passed: store all parts and tell the gate.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      planned_parts_ = planned_scan.parts;
      gate_.on_plan_succeeded();
    }

    response->success = true;
    response->message = "planned " + std::to_string(poses.size()) + " poses: " +
      kMoveToReadyPartName + " " + part_duration_text(planned_scan, kMoveToReadyPartName) + ", " +
      kApproachPartName + " " + part_duration_text(planned_scan, kApproachPartName) + ", " +
      kCartesianPartName + " " + part_duration_text(planned_scan, kCartesianPartName) +
      ", fraction " + std::to_string(planned_scan.cartesian_fraction) +
      "; the IK solution of pose 0 differs from '" + ready_state_name_ + "' by at most " +
      three_decimals(planned_scan.ik_distance_from_ready_rad) +
      " rad. Call /scan/execute to move the robot.";
    RCLCPP_INFO(get_logger(), "%s", response->message.c_str());
  }

  /// Make the plan. Returns "" on success (planned_scan is filled), otherwise the reason why the
  /// plan is refused. May throw (MoveIt or a check threw); the caller turns that into a refusal.
  std::string plan_scan_path(
    const std::vector<geometry_msgs::msg::Pose> & poses, PlannedScan & planned_scan)
  {
    // The current robot state. Null when no joint states arrive (simulation paused or off).
    const moveit::core::RobotStatePtr current_state =
      move_group_->getCurrentState(parameters_.current_state_timeout_s);
    if (!current_state) {
      return "no current robot state within " + one_decimal(parameters_.current_state_timeout_s) +
             " s; is the simulation running and unpaused?";
    }
    moveit::core::robotStateToRobotStateMsg(*current_state, planned_scan.start_state);

    // Whatever happens below (refusal, exception), the MoveGroupInterface start state is set back
    // to the current robot state when this function is left. Covers parts 1 to 3.
    StartStateResetter reset_start_state_at_end(*move_group_);

    // The SRDF group state "ready" as a joint vector in the order of group_variable_names_.
    const std::map<std::string, double> ready_values_by_name =
      move_group_->getNamedTargetValues(ready_state_name_);
    if (ready_values_by_name.empty()) {
      return "the planning group has no state '" + ready_state_name_ + "' (SRDF)";
    }
    std::vector<double> ready_values;
    for (const std::string & variable_name : group_variable_names_) {
      const auto ready_value = ready_values_by_name.find(variable_name);
      if (ready_value == ready_values_by_name.end()) {
        return "the state '" + ready_state_name_ + "' has no value for joint " + variable_name;
      }
      ready_values.push_back(ready_value->second);
    }
    std::vector<double> current_values(group_variable_names_.size());
    current_state->copyJointGroupPositions(joint_group_, current_values);

    // Part 1: free motion (OMPL) from the current state to the joint target "ready". Skipped when
    // every joint is already within ready_tolerance_rad of it. `state_before_approach` is where
    // part 2 starts: the current state, or the end of part 1.
    moveit::core::RobotState state_before_approach(*current_state);
    if (ultrasound_scan_execution::max_joint_distance_rad(current_values, ready_values) <=
      parameters_.ready_tolerance_rad)
    {
      RCLCPP_INFO(get_logger(), "already at %s, part 1 skipped", ready_state_name_.c_str());
    } else {
      move_group_->setStartStateToCurrentState();
      if (!move_group_->setJointValueTarget(ready_values)) {
        return std::string(kMoveToReadyPartName) + " failed: MoveIt rejected the joint target '" +
               ready_state_name_ + "' (outside the joint limits?)";
      }
      MoveGroupInterface::Plan ready_plan;
      const moveit::core::MoveItErrorCode ready_code = move_group_->plan(ready_plan);
      if (!ready_code) {
        return std::string(kMoveToReadyPartName) + " failed: " + error_code_to_text(ready_code);
      }
      state_before_approach = last_state_of_trajectory(
        robot_model_, planning_group_, *current_state, ready_plan.trajectory_);
      planned_scan.parts.push_back({kMoveToReadyPartName, ready_plan.trajectory_});
    }

    // IK of pose 0, seeded from "ready": setFromIK starts from the joint values of the state it
    // is called on, so the solution stays in the arm configuration of "ready" if it can. No
    // validity callback: move_group checks collisions when planning to the solution (part 2).
    moveit::core::RobotState ik_state(*current_state);
    ik_state.setJointGroupPositions(joint_group_, ready_values);
    ik_state.update();
    bool pose_frame_found = false;
    // Pose 0 is given in pose_frame; setFromIK wants it in the robot model frame:
    // pose_in_model_frame = model_from_pose_frame * pose_in_pose_frame (identity here, but correct
    // in general).
    const Eigen::Isometry3d model_from_pose_frame =
      ik_state.getFrameTransform(pose_frame_, &pose_frame_found);
    if (!pose_frame_found) {
      return "the frame '" + pose_frame_ + "' is not known to the robot model";
    }
    const auto & pose_zero = poses.front();
    const Eigen::Isometry3d pose_zero_in_pose_frame =
      Eigen::Translation3d(pose_zero.position.x, pose_zero.position.y, pose_zero.position.z) *
      Eigen::Quaterniond(
      pose_zero.orientation.w, pose_zero.orientation.x, pose_zero.orientation.y,
      pose_zero.orientation.z).normalized();
    const Eigen::Isometry3d pose_zero_in_model_frame =
      model_from_pose_frame * pose_zero_in_pose_frame;
    if (!ik_state.setFromIK(
        joint_group_, pose_zero_in_model_frame, kExpectedEndEffectorLink,
        parameters_.ik_timeout_s))
    {
      return "no IK solution for pose 0 " + position_to_text(pose_zero) + " within " +
             one_decimal(parameters_.ik_timeout_s) + " s, seeded from '" + ready_state_name_ + "'";
    }
    std::vector<double> ik_solution_values(group_variable_names_.size());
    ik_state.copyJointGroupPositions(joint_group_, ik_solution_values);
    planned_scan.ik_distance_from_ready_rad =
      ultrasound_scan_execution::max_joint_distance_rad(ik_solution_values, ready_values);

    // Part 2: free motion from the start of part 2 to the joint target "IK solution of pose 0".
    move_group_->setStartState(state_before_approach);
    if (!move_group_->setJointValueTarget(ik_solution_values)) {
      return "approach from '" + ready_state_name_ + "' to pose 0 " + position_to_text(pose_zero) +
             " failed: MoveIt rejected the IK solution as a joint target";
    }
    MoveGroupInterface::Plan approach_plan;
    const moveit::core::MoveItErrorCode approach_code = move_group_->plan(approach_plan);
    if (!approach_code) {
      return "approach from '" + ready_state_name_ + "' to pose 0 " + position_to_text(pose_zero) +
             " failed: " + error_code_to_text(approach_code);
    }
    planned_scan.parts.push_back({kApproachPartName, approach_plan.trajectory_});

    // Part 3: Cartesian path through poses 1..N-1. It starts where the approach ends (the last
    // waypoint of the approach trajectory), not at the current robot state.
    std::vector<geometry_msgs::msg::Pose> cartesian_waypoints(poses.begin() + 1, poses.end());
    moveit_msgs::msg::MoveItErrorCodes cartesian_error_code;
    moveit_msgs::msg::RobotTrajectory cartesian_trajectory;
    const moveit::core::RobotState state_before_cartesian = last_state_of_trajectory(
      robot_model_, planning_group_, state_before_approach, approach_plan.trajectory_);
    move_group_->setStartState(state_before_cartesian);
    // avoid_collisions = true: move_group checks every interpolated state against the planning
    // scene (table, phantom).
    const double fraction = move_group_->computeCartesianPath(
      cartesian_waypoints, parameters_.cartesian_step_m, parameters_.jump_threshold,
      cartesian_trajectory, true, &cartesian_error_code);
    planned_scan.parts.push_back({kCartesianPartName, cartesian_trajectory});

    // MoveIt returns -1.0 on error. This must be handled before the fraction check below,
    // which throws for values outside [0, 1]. Written so that NaN is refused too.
    if (!(fraction >= 0.0)) {
      return "Cartesian path computation failed: " + error_code_to_text(cartesian_error_code);
    }
    planned_scan.cartesian_fraction = fraction;

    // A result of 1.0 is always acceptable; only a partial result needs the check.
    if (fraction < 1.0 &&
      !ultrasound_scan_execution::is_path_fraction_acceptable(
        fraction, parameters_.minimum_path_fraction))
    {
      const std::size_t unreached_index = ultrasound_scan_execution::first_unreached_pose_index(
        fraction, cartesian_waypoints.size());
      return "Cartesian path reached only " + one_decimal(100.0 * fraction) +
             " % of the path, but at least " +
             one_decimal(100.0 * parameters_.minimum_path_fraction) + " % is required: pose " +
             std::to_string(unreached_index) + " of " + std::to_string(poses.size()) + " " +
             position_to_text(poses[unreached_index]) +
             " not reached (the pose may be out of reach, in collision, or need a joint jump)";
    }

    // Velocity guard on every part: refuse a trajectory faster than the scaling allows.
    const std::string older_moveit_hint =
      "; is MoveIt older than 2.5.10? (Cartesian scaling was added in 2.5.10)";
    for (const PlannedPart & part : planned_scan.parts) {
      const auto violation = ultrasound_scan_execution::find_joint_velocity_violation(
        part.trajectory.joint_trajectory, max_velocity_rad_s_, parameters_.max_velocity_scaling,
        parameters_.velocity_guard_margin);
      if (violation) {
        return part.name + " trajectory too fast: " + *violation + older_moveit_hint;
      }
    }
    return "";
  }

  /// Publish all parts of a plan, in order, on /display_planned_path (RViz shows them), starting
  /// from the robot state of planning time.
  void publish_display_trajectory(const PlannedScan & planned_scan)
  {
    moveit_msgs::msg::DisplayTrajectory display_message;
    display_message.model_id = robot_model_->getName();
    display_message.trajectory_start = planned_scan.start_state;
    for (const PlannedPart & part : planned_scan.parts) {
      display_message.trajectory.push_back(part.trajectory);
    }
    display_publisher_->publish(display_message);
  }

  /// Answer a /scan/plan request with a refusal after planning started: the gate leaves the
  /// planning state and the stored plan is dropped (on_plan_failed); the message is logged as a
  /// warning and returned to the caller.
  void refuse_plan(const std::shared_ptr<Trigger::Response> & response, const std::string & message)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      gate_.on_plan_failed();
    }
    refuse_without_changing_gate(response, message);
  }

  /// Answer a /scan/plan request with a refusal and leave the gate exactly as it is. Used when
  /// planning was never started (a motion runs or a plan is already being made).
  void refuse_without_changing_gate(
    const std::shared_ptr<Trigger::Response> & response, const std::string & message)
  {
    RCLCPP_WARN(get_logger(), "/scan/plan refused: %s", message.c_str());
    response->success = false;
    response->message = message;
  }

  /// /scan/execute: the only place where the robot moves. Blocks until the motion is over.
  void handle_execute_request(const std::shared_ptr<Trigger::Response> & response)
  {
    std::vector<PlannedPart> parts;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::string refusal_reason = gate_.execute_refusal_reason();
      if (!refusal_reason.empty()) {
        RCLCPP_WARN(get_logger(), "/scan/execute refused: %s", refusal_reason.c_str());
        response->success = false;
        response->message = refusal_reason;
        return;
      }
      parts = planned_parts_;
      gate_.on_execution_started();
      abort_requested_ = false;
    }
    // The mutex is released here and never held during execute(): /scan/abort and new poses
    // need it.

    std::string message;
    bool succeeded = false;
    try {
      succeeded = run_parts(parts, message);
    } catch (const std::exception & error) {
      message = std::string("execution stopped by an error: ") + error.what();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      gate_.on_execution_finished();
    }
    // Note: MoveIt itself refuses a trajectory whose first point is more than
    // allowed_start_tolerance (0.01 rad, set in the launch file) away from the current robot
    // state, so a robot that was moved after planning is caught there and not by this node.
    response->success = succeeded;
    response->message = message;
    if (succeeded) {
      RCLCPP_INFO(get_logger(), "/scan/execute: %s", message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "/scan/execute failed: %s", message.c_str());
    }
  }

  /// Execute the parts of the plan one after the other (move to ready if present, approach,
  /// Cartesian path). Returns true only if every part finished with SUCCESS and no abort was
  /// requested; `message` says what happened.
  ///
  /// Remaining gap in /scan/abort handling (accepted for P2): MoveGroupInterface::execute()
  /// blocks and sends its goal to move_group internally, so this node cannot tell when move_group
  /// has accepted the goal. A stop() in the few milliseconds before that is missed: the part then
  /// runs to the end, and the reply says "abort came too late" (the flag is checked before and
  /// after each execute() to keep the gap that small). It is accepted for P2 because this is a
  /// simulation, the path is short, and the real robot has its own stop button. P8 (contact
  /// executor) replaces execute() by our own ExecuteTrajectory action client with goal handles
  /// and cancel, which closes the gap.
  bool run_parts(const std::vector<PlannedPart> & parts, std::string & message)
  {
    for (std::size_t part_index = 0; part_index < parts.size(); ++part_index) {
      const PlannedPart & part = parts[part_index];
      const bool is_last_part = (part_index + 1 == parts.size());

      if (abort_requested_) {
        message = "aborted before the " + part.name;
        return false;
      }
      const moveit::core::MoveItErrorCode part_code = move_group_->execute(part.trajectory);
      if (abort_requested_) {
        if (part_code) {
          message = "abort came too late: the " + part.name + " ran to the end";
          if (!is_last_part) {
            message += "; nothing after it was started";
          }
        } else {
          message = "aborted during the " + part.name;
        }
        return false;
      }
      if (!part_code) {
        message = part.name + " failed: " + error_code_to_text(part_code);
        return false;
      }
    }
    message = "scan path executed";
    return true;
  }

  /// /scan/abort: stop the running motion, if any.
  void handle_abort_request(const std::shared_ptr<Trigger::Response> & response)
  {
    bool motion_running = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      motion_running = gate_.is_executing();
    }
    if (!motion_running) {
      response->success = false;
      response->message = "no motion running";
      return;
    }
    abort_requested_ = true;
    move_group_->stop();
    response->success = true;
    response->message = "stop sent";
    RCLCPP_WARN(get_logger(), "/scan/abort: stop sent to MoveIt");
  }

  // Parameters.
  std::string planning_group_;
  std::string pose_frame_;
  std::string ready_state_name_;
  ultrasound_scan_execution::ScanExecutorParameters parameters_{};

  // Callback groups (see the constructor).
  rclcpp::CallbackGroup::SharedPtr poses_and_plan_group_;
  rclcpp::CallbackGroup::SharedPtr execute_group_;
  rclcpp::CallbackGroup::SharedPtr abort_group_;

  // MoveIt and the limits taken from the robot model.
  std::unique_ptr<MoveGroupInterface> move_group_;
  moveit::core::RobotModelConstPtr robot_model_;
  const moveit::core::JointModelGroup * joint_group_ = nullptr;
  /// Joint variable names of the planning group, in the order of all joint value vectors.
  std::vector<std::string> group_variable_names_;
  std::map<std::string, double> max_velocity_rad_s_;

  // Communication.
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr path_poses_subscription_;
  rclcpp::Service<Trigger>::SharedPtr plan_service_;
  rclcpp::Service<Trigger>::SharedPtr execute_service_;
  rclcpp::Service<Trigger>::SharedPtr abort_service_;

  // Shared state. mutex_ guards poses_, planned_parts_ and gate_; it is never held while
  // a motion runs. abort_requested_ is atomic because /scan/abort sets it from another thread.
  std::mutex mutex_;
  std::vector<geometry_msgs::msg::Pose> poses_;
  std::vector<PlannedPart> planned_parts_;
  ultrasound_scan_execution::ScanPlanGate gate_;
  std::atomic<bool> abort_requested_{false};
};

}  // namespace

/// Start rclcpp and run the scan path executor until shutdown (Ctrl-C).
/// Returns 0 after a normal shutdown, 1 if a parameter is invalid or MoveIt cannot be set up.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<ScanPathExecutor> node;
  try {
    node = std::make_shared<ScanPathExecutor>();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("scan_path_executor"), "%s", error.what());
    rclcpp::shutdown();
    return kExitFailure;
  }

  // 4 threads: one per callback group (pose/plan, execute, abort) plus one for the node's default
  // group, which MoveGroupInterface uses for its own replies. A blocking execute() (in the
  // execute group) must stop none of the others. The execute group is reentrant, so a second
  // /scan/execute during a motion can run on any free thread (only one thread is blocked in
  // execute()) and is refused at once by the gate.
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), kExecutorThreadCount);
  executor.add_node(node);

  // The executor spins in a background thread BEFORE the MoveGroupInterface is built: building
  // it contacts move_group (action servers, robot state) and needs the node to be served while
  // it waits. The main thread then builds it and opens the topic and services.
  std::thread spin_thread([&executor]() {executor.spin();});

  bool started = false;
  try {
    started = node->start();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "Start-up failed: %s", error.what());
  }
  if (!started) {
    rclcpp::shutdown();
  }
  spin_thread.join();
  rclcpp::shutdown();
  return started ? kExitSuccess : kExitFailure;
}
