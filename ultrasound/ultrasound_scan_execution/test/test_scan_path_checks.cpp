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

// Unit tests for the pure helper functions of the scan path executor (scan_path_checks.hpp).

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "ultrasound_scan_execution/scan_path_checks.hpp"

using ultrasound_scan_execution::find_joint_velocity_violation;
using ultrasound_scan_execution::first_unreached_pose_index;
using ultrasound_scan_execution::max_joint_distance_rad;
using ultrasound_scan_execution::ScanExecutorParameters;
using ultrasound_scan_execution::validate_executor_parameters;
using ultrasound_scan_execution::validate_path_poses;

namespace
{

const double kNotANumber = std::numeric_limits<double>::quiet_NaN();
const double kInfinity = std::numeric_limits<double>::infinity();

/// Five valid poses in frame panda_link0: positions along y, probe_tip z axis pointing down.
geometry_msgs::msg::PoseArray make_valid_pose_array()
{
  geometry_msgs::msg::PoseArray pose_array;
  pose_array.header.frame_id = "panda_link0";
  for (int index = 0; index < 5; ++index) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = 0.5;
    pose.position.y = -0.10 + 0.05 * index;
    pose.position.z = 0.20;
    pose.orientation.x = 0.7071068;
    pose.orientation.y = 0.7071068;
    pose.orientation.z = 0.0;
    pose.orientation.w = 0.0;
    pose_array.poses.push_back(pose);
  }
  return pose_array;
}

/// Trajectory with joints j1 and j2 and one point per entry of `velocity_pairs` (rad/s).
trajectory_msgs::msg::JointTrajectory make_trajectory(
  const std::vector<std::pair<double, double>> & velocity_pairs)
{
  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.joint_names = {"j1", "j2"};
  for (const auto & velocity_pair : velocity_pairs) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.velocities = {velocity_pair.first, velocity_pair.second};
    trajectory.points.push_back(point);
  }
  return trajectory;
}

/// Joint velocity limits (rad/s) of the test joints.
const std::map<std::string, double> kLimits = {{"j1", 2.0}, {"j2", 1.0}};

/// Parameters equal to the defaults of the node.
ScanExecutorParameters make_default_parameters()
{
  return ScanExecutorParameters{1.0, 0.005, 5.0, 0.1, 0.1, 0.05, 5.0, 5.0, 0.01, 0.5};
}

/// Returns the text of the std::invalid_argument thrown by `call`, or "" if nothing is thrown.
template<typename Callable>
std::string thrown_message(Callable call)
{
  try {
    call();
  } catch (const std::invalid_argument & error) {
    return error.what();
  }
  return "";
}

}  // namespace

// ---- validate_path_poses ----

TEST(ValidatePathPoses, FiveValidPosesPass)
{
  EXPECT_NO_THROW(validate_path_poses(make_valid_pose_array(), "panda_link0"));
}

TEST(ValidatePathPoses, WrongFrameThrowsAndNamesBothFrames)
{
  auto pose_array = make_valid_pose_array();
  pose_array.header.frame_id = "world";
  const std::string message =
    thrown_message([&]() {validate_path_poses(pose_array, "panda_link0");});
  EXPECT_NE(message.find("world"), std::string::npos);
  EXPECT_NE(message.find("panda_link0"), std::string::npos);
}

TEST(ValidatePathPoses, ZeroAndOnePoseThrow)
{
  auto pose_array = make_valid_pose_array();
  pose_array.poses.resize(1);
  EXPECT_THROW(validate_path_poses(pose_array, "panda_link0"), std::invalid_argument);
  pose_array.poses.clear();
  EXPECT_THROW(validate_path_poses(pose_array, "panda_link0"), std::invalid_argument);
}

TEST(ValidatePathPoses, NanPositionThrowsAndNamesThePoseIndex)
{
  auto pose_array = make_valid_pose_array();
  pose_array.poses[3].position.y = kNotANumber;
  const std::string message =
    thrown_message([&]() {validate_path_poses(pose_array, "panda_link0");});
  EXPECT_NE(message.find("3"), std::string::npos);
}

TEST(ValidatePathPoses, InfiniteOrientationThrows)
{
  auto pose_array = make_valid_pose_array();
  pose_array.poses[1].orientation.x = kInfinity;
  EXPECT_THROW(validate_path_poses(pose_array, "panda_link0"), std::invalid_argument);
}

TEST(ValidatePathPoses, ZeroQuaternionThrows)
{
  auto pose_array = make_valid_pose_array();
  pose_array.poses[2].orientation.x = 0.0;
  pose_array.poses[2].orientation.y = 0.0;
  pose_array.poses[2].orientation.z = 0.0;
  pose_array.poses[2].orientation.w = 0.0;
  EXPECT_THROW(validate_path_poses(pose_array, "panda_link0"), std::invalid_argument);
}

TEST(ValidatePathPoses, NonUnitNonZeroQuaternionPasses)
{
  auto pose_array = make_valid_pose_array();
  pose_array.poses[0].orientation.x = 0.0;
  pose_array.poses[0].orientation.y = 0.0;
  pose_array.poses[0].orientation.z = 0.0;
  pose_array.poses[0].orientation.w = 2.0;
  EXPECT_NO_THROW(validate_path_poses(pose_array, "panda_link0"));
}

// ---- first_unreached_pose_index ----

TEST(FirstUnreachedPoseIndex, FourSegments)
{
  EXPECT_EQ(first_unreached_pose_index(0.0, 4), 1u);
  EXPECT_EQ(first_unreached_pose_index(0.25, 4), 2u);
  EXPECT_EQ(first_unreached_pose_index(0.5, 4), 3u);
  EXPECT_EQ(first_unreached_pose_index(0.6, 4), 3u);
  EXPECT_EQ(first_unreached_pose_index(0.99, 4), 4u);
}

TEST(FirstUnreachedPoseIndex, RoundingBelowABoundaryDoesNotNameThePoseBefore)
{
  // 1.0 / 49 * 49 is 0.9999999999999999 in double, so a plain floor gives 0 and would name
  // pose 1. Segment 1 failed at its first step, so pose 2 is the first one not reached.
  // This test must fail without the 1e-9 tolerance in first_unreached_pose_index.
  EXPECT_EQ(first_unreached_pose_index(1.0 / 49.0, 49), 2u);
}

TEST(FirstUnreachedPoseIndex, FractionJustBelowOneIsClampedToTheLastPose)
{
  EXPECT_EQ(first_unreached_pose_index(std::nextafter(1.0, 0.0), 4), 4u);
}

TEST(FirstUnreachedPoseIndex, InvalidArgumentsThrow)
{
  EXPECT_THROW(first_unreached_pose_index(kNotANumber, 4), std::invalid_argument);
  EXPECT_THROW(first_unreached_pose_index(-0.1, 4), std::invalid_argument);
  EXPECT_THROW(first_unreached_pose_index(1.0, 4), std::invalid_argument);
  EXPECT_THROW(first_unreached_pose_index(1.5, 4), std::invalid_argument);
  EXPECT_THROW(first_unreached_pose_index(0.5, 0), std::invalid_argument);
}

// ---- find_joint_velocity_violation ----
// Limits j1 2.0 and j2 1.0 rad/s, scaling 0.1, margin 0.05: allowed 0.21 and 0.105 rad/s.

TEST(JointVelocityViolation, PointsWithinTheLimitGiveNoMessage)
{
  const auto trajectory = make_trajectory({{0.0, 0.0}, {0.2, 0.1}, {-0.2, -0.1}});
  EXPECT_FALSE(find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05).has_value());
}

TEST(JointVelocityViolation, ExactlyAtTheAllowedValueIsNotAViolation)
{
  const auto trajectory = make_trajectory({{0.0, 0.105}});
  EXPECT_FALSE(find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05).has_value());
}

TEST(JointVelocityViolation, MessageNamesJointAndPointIndex)
{
  const auto trajectory = make_trajectory({{0.0, 0.0}, {0.0, 0.05}, {0.0, 0.11}});
  const auto message = find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05);
  ASSERT_TRUE(message.has_value());
  EXPECT_NE(message->find("j2"), std::string::npos);
  EXPECT_NE(message->find("2"), std::string::npos);
}

TEST(JointVelocityViolation, NegativeVelocityIsCheckedByItsMagnitude)
{
  const auto trajectory = make_trajectory({{-0.25, 0.0}});
  const auto message = find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05);
  ASSERT_TRUE(message.has_value());
  EXPECT_NE(message->find("j1"), std::string::npos);
}

TEST(JointVelocityViolation, PointWithoutVelocitiesGivesAMessage)
{
  auto trajectory = make_trajectory({{0.0, 0.0}, {0.0, 0.0}});
  trajectory.points[1].velocities.clear();
  EXPECT_TRUE(find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05).has_value());
}

TEST(JointVelocityViolation, NanVelocityGivesAMessage)
{
  const auto trajectory = make_trajectory({{kNotANumber, 0.0}});
  EXPECT_TRUE(find_joint_velocity_violation(trajectory, kLimits, 0.1, 0.05).has_value());
}

TEST(JointVelocityViolation, MissingLimitThrows)
{
  const auto trajectory = make_trajectory({{0.0, 0.0}});
  const std::map<std::string, double> limits_without_j2 = {{"j1", 2.0}};
  EXPECT_THROW(
    find_joint_velocity_violation(trajectory, limits_without_j2, 0.1, 0.05),
    std::invalid_argument);
}

TEST(JointVelocityViolation, BadScalingOrMarginThrows)
{
  const auto trajectory = make_trajectory({{0.0, 0.0}});
  EXPECT_THROW(
    find_joint_velocity_violation(trajectory, kLimits, 0.0, 0.05),
    std::invalid_argument);
  EXPECT_THROW(
    find_joint_velocity_violation(trajectory, kLimits, 1.5, 0.05),
    std::invalid_argument);
  EXPECT_THROW(
    find_joint_velocity_violation(trajectory, kLimits, kNotANumber, 0.05),
    std::invalid_argument);
  EXPECT_THROW(
    find_joint_velocity_violation(trajectory, kLimits, 0.1, -0.01),
    std::invalid_argument);
}

// ---- validate_executor_parameters ----

TEST(ValidateExecutorParameters, DefaultsPass)
{
  EXPECT_NO_THROW(validate_executor_parameters(make_default_parameters()));
}

TEST(ValidateExecutorParameters, EdgeValuesInsideTheRangesPass)
{
  auto parameters = make_default_parameters();
  parameters.minimum_path_fraction = 1.0;
  EXPECT_NO_THROW(validate_executor_parameters(parameters));
  parameters.minimum_path_fraction = 0.0;
  EXPECT_NO_THROW(validate_executor_parameters(parameters));
  parameters = make_default_parameters();
  parameters.jump_threshold = 0.0;
  EXPECT_NO_THROW(validate_executor_parameters(parameters));
}

TEST(ValidateExecutorParameters, EachParameterJustOutsideItsRangeThrowsWithItsName)
{
  const auto expect_named_failure =
    [](const std::string & name, auto set_bad_value) {
      auto parameters = make_default_parameters();
      set_bad_value(parameters);
      const std::string message = thrown_message([&]() {validate_executor_parameters(parameters);});
      EXPECT_NE(message.find(name), std::string::npos) << "parameter " << name << ": " << message;
    };
  expect_named_failure(
    "minimum_path_fraction", [](auto & p) {p.minimum_path_fraction = 1.01;});
  expect_named_failure(
    "minimum_path_fraction", [](auto & p) {p.minimum_path_fraction = -0.01;});
  expect_named_failure("cartesian_step_m", [](auto & p) {p.cartesian_step_m = 0.0;});
  expect_named_failure("jump_threshold", [](auto & p) {p.jump_threshold = -0.1;});
  expect_named_failure("max_velocity_scaling", [](auto & p) {p.max_velocity_scaling = 0.0;});
  expect_named_failure("max_velocity_scaling", [](auto & p) {p.max_velocity_scaling = 1.01;});
  expect_named_failure(
    "max_acceleration_scaling", [](auto & p) {p.max_acceleration_scaling = 0.0;});
  expect_named_failure(
    "max_acceleration_scaling", [](auto & p) {p.max_acceleration_scaling = 1.01;});
  expect_named_failure(
    "velocity_guard_margin", [](auto & p) {p.velocity_guard_margin = -0.01;});
  expect_named_failure("planning_time_s", [](auto & p) {p.planning_time_s = 0.0;});
  expect_named_failure(
    "current_state_timeout_s", [](auto & p) {p.current_state_timeout_s = 0.0;});
  expect_named_failure("ready_tolerance_rad", [](auto & p) {p.ready_tolerance_rad = 0.0;});
  expect_named_failure(
    "ready_tolerance_rad", [](auto & p) {p.ready_tolerance_rad = kNotANumber;});
  expect_named_failure("ik_timeout_s", [](auto & p) {p.ik_timeout_s = 0.0;});
}

TEST(ValidateExecutorParameters, NanAndInfinityAreAlwaysInvalid)
{
  auto parameters = make_default_parameters();
  parameters.jump_threshold = kInfinity;
  EXPECT_THROW(validate_executor_parameters(parameters), std::invalid_argument);
  parameters = make_default_parameters();
  parameters.velocity_guard_margin = kNotANumber;
  EXPECT_THROW(validate_executor_parameters(parameters), std::invalid_argument);
  parameters = make_default_parameters();
  parameters.minimum_path_fraction = kNotANumber;
  EXPECT_THROW(validate_executor_parameters(parameters), std::invalid_argument);
}

// ---- max_joint_distance_rad ----

TEST(MaxJointDistance, EqualVectorsGiveZero)
{
  EXPECT_DOUBLE_EQ(max_joint_distance_rad({0.1, -0.2, 3.0}, {0.1, -0.2, 3.0}), 0.0);
}

TEST(MaxJointDistance, ReturnsTheLargestAbsoluteDifference)
{
  // |0 - 0.5| = 0.5 and |1 - (-1)| = 2.0, so the result is 2.0 (sign ignored, order irrelevant).
  EXPECT_DOUBLE_EQ(max_joint_distance_rad({0.0, 1.0}, {0.5, -1.0}), 2.0);
  EXPECT_DOUBLE_EQ(max_joint_distance_rad({0.5, -1.0}, {0.0, 1.0}), 2.0);
}

TEST(MaxJointDistance, SizeMismatchEmptyAndNanThrow)
{
  EXPECT_THROW(max_joint_distance_rad({0.0, 1.0}, {0.0}), std::invalid_argument);
  EXPECT_THROW(max_joint_distance_rad({}, {}), std::invalid_argument);
  EXPECT_THROW(max_joint_distance_rad({0.0, kNotANumber}, {0.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(max_joint_distance_rad({0.0, 1.0}, {0.0, kNotANumber}), std::invalid_argument);
}
