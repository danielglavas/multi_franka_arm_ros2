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

// Implements the pure helper functions of the scan path executor (see scan_path_checks.hpp).

#include "ultrasound_scan_execution/scan_path_checks.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ultrasound_scan_execution
{

namespace
{

/// Smallest quaternion norm that is still accepted as a direction (a zero quaternion has none).
constexpr double kMinimumQuaternionNorm = 1e-6;

/// Tolerance added before the floor in first_unreached_pose_index (explained there).
constexpr double kFractionRoundingTolerance = 1e-9;

/// Return `value` as text (default stream formatting, enough digits for a message).
std::string number_to_text(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

/// Throws std::invalid_argument naming `parameter_name` unless `is_valid` is true.
/// `requirement` is the human readable range, for example "in (0, 1]".
void require_parameter(
  bool is_valid, const std::string & parameter_name, const std::string & requirement, double value)
{
  if (!is_valid) {
    throw std::invalid_argument(
            "parameter " + parameter_name + " must be a finite number " + requirement +
            ", but is " + number_to_text(value));
  }
}

}  // namespace

void validate_path_poses(
  const geometry_msgs::msg::PoseArray & path_poses, const std::string & expected_frame)
{
  if (path_poses.header.frame_id != expected_frame) {
    throw std::invalid_argument(
            "poses are in frame '" + path_poses.header.frame_id + "' but frame '" +
            expected_frame + "' is required");
  }
  if (path_poses.poses.size() < 2) {
    throw std::invalid_argument(
            "at least 2 poses are needed (one approach target and one path point), but got " +
            std::to_string(path_poses.poses.size()));
  }
  for (std::size_t index = 0; index < path_poses.poses.size(); ++index) {
    const auto & position = path_poses.poses[index].position;
    const auto & orientation = path_poses.poses[index].orientation;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
      throw std::invalid_argument(
              "pose " + std::to_string(index) + " has a position that is not a finite number");
    }
    if (!std::isfinite(orientation.x) || !std::isfinite(orientation.y) ||
      !std::isfinite(orientation.z) || !std::isfinite(orientation.w))
    {
      throw std::invalid_argument(
              "pose " + std::to_string(index) + " has an orientation that is not a finite number");
    }
    // Quaternion norm = sqrt(x^2 + y^2 + z^2 + w^2). A zero quaternion has no direction. Other
    // lengths are accepted: MoveIt normalises the quaternion.
    const double norm = std::sqrt(
      orientation.x * orientation.x + orientation.y * orientation.y +
      orientation.z * orientation.z + orientation.w * orientation.w);
    if (norm < kMinimumQuaternionNorm) {
      throw std::invalid_argument(
              "pose " + std::to_string(index) + " has a zero quaternion (norm " +
              number_to_text(norm) + ")");
    }
  }
}

std::size_t first_unreached_pose_index(
  double achieved_fraction, std::size_t cartesian_segment_count)
{
  // NaN compares false with everything, so it is tested on its own.
  if (std::isnan(achieved_fraction) || achieved_fraction < 0.0 || achieved_fraction >= 1.0) {
    throw std::invalid_argument(
            "achieved_fraction must be a number in [0, 1), but is " +
            number_to_text(achieved_fraction));
  }
  if (cartesian_segment_count == 0) {
    throw std::invalid_argument("cartesian_segment_count must be at least 1, but is 0");
  }

  // MoveIt returns i / N when segment i fails at its first step. Multiplying back, (i / N) * N can
  // round to just below i when N is not a power of two (for example 1.0 / 49 * 49 =
  // 0.9999999999999999), and a plain floor would then name a pose one too early. A real partial
  // segment adds about 1 / (N * steps per segment), far more than 1e-9, so adding this tolerance
  // never moves a real value over a boundary.
  const double segments_reached_exact =
    achieved_fraction * static_cast<double>(cartesian_segment_count) + kFractionRoundingTolerance;
  const auto segments_reached = static_cast<std::size_t>(std::floor(segments_reached_exact));

  // Fractions just below 1 would give N after the tolerance; the unreached segment is at most N-1.
  const std::size_t reached_clamped = std::min(segments_reached, cartesian_segment_count - 1);
  // Pose 0 is the approach target, so segment k ends at pose k + 1.
  return reached_clamped + 1;
}

std::optional<std::string> find_joint_velocity_violation(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::map<std::string, double> & max_velocity_rad_s,
  double velocity_scaling, double margin)
{
  if (!(std::isfinite(velocity_scaling) && velocity_scaling > 0.0 && velocity_scaling <= 1.0)) {
    throw std::invalid_argument(
            "velocity_scaling must be in (0, 1], but is " + number_to_text(velocity_scaling));
  }
  if (!(std::isfinite(margin) && margin >= 0.0)) {
    throw std::invalid_argument(
            "margin must be a finite number >= 0, but is " + number_to_text(margin));
  }

  // Allowed |velocity| per joint (rad/s) = velocity_scaling * limit * (1 + margin).
  // Looked up before the points, so a missing limit is reported even without any points.
  std::vector<double> allowed_rad_s;
  allowed_rad_s.reserve(trajectory.joint_names.size());
  for (const std::string & joint_name : trajectory.joint_names) {
    const auto limit = max_velocity_rad_s.find(joint_name);
    if (limit == max_velocity_rad_s.end()) {
      throw std::invalid_argument("no velocity limit known for joint '" + joint_name + "'");
    }
    allowed_rad_s.push_back(velocity_scaling * limit->second * (1.0 + margin));
  }

  for (std::size_t point_index = 0; point_index < trajectory.points.size(); ++point_index) {
    const auto & velocities = trajectory.points[point_index].velocities;
    if (velocities.size() != trajectory.joint_names.size()) {
      return "trajectory point " + std::to_string(point_index) + " has " +
             std::to_string(velocities.size()) + " velocities for " +
             std::to_string(trajectory.joint_names.size()) +
             " joints (is the trajectory timed?), so its speed cannot be checked";
    }
    for (std::size_t joint_index = 0; joint_index < velocities.size(); ++joint_index) {
      const double speed_rad_s = std::abs(velocities[joint_index]);
      // Written as "not <=" so that a NaN velocity counts as a violation too.
      if (!(speed_rad_s <= allowed_rad_s[joint_index])) {
        return "trajectory point " + std::to_string(point_index) + ", joint " +
               trajectory.joint_names[joint_index] + ": |velocity| " +
               number_to_text(speed_rad_s) + " rad/s is above the allowed " +
               number_to_text(allowed_rad_s[joint_index]) + " rad/s";
      }
    }
  }
  return std::nullopt;
}

void validate_executor_parameters(const ScanExecutorParameters & parameters)
{
  const auto in_closed_range = [](double value, double lower, double upper) {
      return std::isfinite(value) && value >= lower && value <= upper;
    };
  const auto positive = [](double value) {
      return std::isfinite(value) && value > 0.0;
    };
  const auto not_negative = [](double value) {
      return std::isfinite(value) && value >= 0.0;
    };

  require_parameter(
    in_closed_range(parameters.minimum_path_fraction, 0.0, 1.0), "minimum_path_fraction",
    "in [0, 1]", parameters.minimum_path_fraction);
  require_parameter(
    positive(parameters.cartesian_step_m), "cartesian_step_m", "> 0 (m)",
    parameters.cartesian_step_m);
  require_parameter(
    not_negative(parameters.jump_threshold), "jump_threshold", ">= 0", parameters.jump_threshold);
  require_parameter(
    positive(parameters.max_velocity_scaling) && parameters.max_velocity_scaling <= 1.0,
    "max_velocity_scaling", "in (0, 1]", parameters.max_velocity_scaling);
  require_parameter(
    positive(parameters.max_acceleration_scaling) && parameters.max_acceleration_scaling <= 1.0,
    "max_acceleration_scaling", "in (0, 1]", parameters.max_acceleration_scaling);
  require_parameter(
    not_negative(parameters.velocity_guard_margin), "velocity_guard_margin", ">= 0",
    parameters.velocity_guard_margin);
  require_parameter(
    positive(parameters.planning_time_s), "planning_time_s", "> 0 (s)",
    parameters.planning_time_s);
  require_parameter(
    positive(parameters.current_state_timeout_s), "current_state_timeout_s", "> 0 (s)",
    parameters.current_state_timeout_s);
  require_parameter(
    positive(parameters.ready_tolerance_rad), "ready_tolerance_rad", "> 0 (rad)",
    parameters.ready_tolerance_rad);
  require_parameter(
    positive(parameters.ik_timeout_s), "ik_timeout_s", "> 0 (s)", parameters.ik_timeout_s);
}

double max_joint_distance_rad(
  const std::vector<double> & joint_values_a, const std::vector<double> & joint_values_b)
{
  if (joint_values_a.size() != joint_values_b.size()) {
    throw std::invalid_argument(
            "joint vectors have different sizes: " + std::to_string(joint_values_a.size()) +
            " and " + std::to_string(joint_values_b.size()));
  }
  if (joint_values_a.empty()) {
    throw std::invalid_argument("joint vectors must not be empty");
  }
  // distance = max over joints i of |a_i - b_i| (the largest single-joint difference).
  double largest_difference_rad = 0.0;
  for (std::size_t joint_index = 0; joint_index < joint_values_a.size(); ++joint_index) {
    if (!std::isfinite(joint_values_a[joint_index]) ||
      !std::isfinite(joint_values_b[joint_index]))
    {
      throw std::invalid_argument(
              "joint value " + std::to_string(joint_index) + " is not a finite number");
    }
    largest_difference_rad = std::max(
      largest_difference_rad, std::abs(joint_values_a[joint_index] - joint_values_b[joint_index]));
  }
  return largest_difference_rad;
}

}  // namespace ultrasound_scan_execution
