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

// Declares the pure helper functions of the scan path executor: the pose list check, the
// "which pose was not reached" calculation, the joint velocity guard, the parameter check and the
// joint distance between two arm configurations.
// None of them uses a node or calls MoveIt, so they can be unit tested without ROS running.

#ifndef ULTRASOUND_SCAN_EXECUTION__SCAN_PATH_CHECKS_HPP_
#define ULTRASOUND_SCAN_EXECUTION__SCAN_PATH_CHECKS_HPP_

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace ultrasound_scan_execution
{

/// Checks a list of probe_tip poses (positions in metres, orientations as quaternions x y z w)
/// that arrived on /scan/path_poses.
/// Throws std::invalid_argument (message says what is wrong and, for a pose, its index) if:
/// header.frame_id != expected_frame; fewer than 2 poses; any position or orientation component
/// is not finite; any quaternion has norm below 1e-6. Otherwise returns normally.
void validate_path_poses(
  const geometry_msgs::msg::PoseArray & path_poses, const std::string & expected_frame);

/// Index (into the full pose list, where pose 0 is the approach target and the start of the
/// Cartesian path) of the first pose the Cartesian path did not reach.
/// achieved_fraction: MoveIt's returned fraction (unitless), must be in [0, 1) (NaN, < 0, >= 1
/// throw std::invalid_argument). cartesian_segment_count: number of Cartesian waypoints = pose
/// count - 1, must be >= 1 (0 throws).
/// Result in [1, cartesian_segment_count].
/// Computed as: reached = floor(achieved_fraction * cartesian_segment_count + 1e-9), clamped to
/// at most cartesian_segment_count - 1; result = reached + 1.
std::size_t first_unreached_pose_index(
  double achieved_fraction, std::size_t cartesian_segment_count);

/// Checks every point of a timed joint trajectory against
/// velocity_scaling * max_velocity_rad_s[joint] * (1 + margin).
/// Velocities are in rad/s, velocity_scaling and margin are unitless.
/// Returns std::nullopt if all are within the limit, otherwise a message naming the first
/// offending point index, joint name, |velocity| in rad/s and the allowed value.
/// Returns a message (not nullopt) if a point has a velocities vector whose size differs from
/// joint_names (for example empty: an untimed trajectory cannot be checked), or a velocity that
/// is not a finite number.
/// Throws std::invalid_argument if a joint of the trajectory has no entry in
/// max_velocity_rad_s, if velocity_scaling is not in (0, 1], or margin is negative or not finite.
std::optional<std::string> find_joint_velocity_violation(
  const trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::map<std::string, double> & max_velocity_rad_s,
  double velocity_scaling, double margin);

/// All numeric parameters of the node in one struct (names as the parameters, same units).
struct ScanExecutorParameters
{
  double minimum_path_fraction;     ///< unitless, [0, 1]
  double cartesian_step_m;          ///< m, > 0
  double jump_threshold;            ///< relative joint jump factor, >= 0 (0 = check off)
  double max_velocity_scaling;      ///< unitless, (0, 1]
  double max_acceleration_scaling;  ///< unitless, (0, 1]
  double velocity_guard_margin;     ///< unitless, >= 0
  double planning_time_s;           ///< s, > 0
  double current_state_timeout_s;   ///< s, > 0
  double ready_tolerance_rad;       ///< rad, > 0; closer than this to "ready" skips the move there
  double ik_timeout_s;              ///< s, > 0, total time for the IK of pose 0
};

/// Throws std::invalid_argument naming the first parameter outside its allowed range (NaN and
/// infinity are always invalid). Ranges are the ones in the comments of ScanExecutorParameters.
void validate_executor_parameters(const ScanExecutorParameters & parameters);

/// Largest absolute difference between two joint vectors (same order, radians):
/// max_i |a_i - b_i|.
/// Throws std::invalid_argument if the sizes differ, either is empty, or a value is not finite.
double max_joint_distance_rad(
  const std::vector<double> & joint_values_a, const std::vector<double> & joint_values_b);

}  // namespace ultrasound_scan_execution

#endif  // ULTRASOUND_SCAN_EXECUTION__SCAN_PATH_CHECKS_HPP_
