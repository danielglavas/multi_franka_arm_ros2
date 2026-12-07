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

// Declares the functions that turn the planning scene YAML file into MoveIt collision objects
// and into allowed collision matrix entries. No node code and no rclcpp: testable without ROS.

#ifndef ULTRASOUND_SCAN_EXECUTION__PLANNING_SCENE_LOADER_HPP_
#define ULTRASOUND_SCAN_EXECUTION__PLANNING_SCENE_LOADER_HPP_

#include <string>
#include <vector>

#include "moveit_msgs/msg/allowed_collision_matrix.hpp"
#include "moveit_msgs/msg/collision_object.hpp"

namespace ultrasound_scan_execution
{

/// One object of the scene file: the MoveIt collision object plus the robot links it may touch.
struct SceneObjectFromFile
{
  moveit_msgs::msg::CollisionObject collision_object;
  std::vector<std::string> allowed_contact_links;
};

/// Read the scene YAML file at `scene_file_path` and return its objects in file order.
/// Each CollisionObject has header.frame_id = the file's frame_id, id, one SolidPrimitive BOX
/// with dimensions = size_m (metres), pose = position_m (metres) and orientation_xyzw
/// (normalised), operation = ADD. Leaves header.stamp zero.
/// Throws std::runtime_error on any problem; the message names the file, the object
/// (index and id if known) and the key.
std::vector<SceneObjectFromFile> load_scene_objects_from_yaml(const std::string & scene_file_path);

/// Same, from YAML text instead of a file (used by the file version and by the tests).
/// `source_name` is used in error messages in place of the file path.
std::vector<SceneObjectFromFile> parse_scene_objects_yaml(
  const std::string & yaml_text, const std::string & source_name);

/// Return `current_acm` with every (object id, allowed contact link) pair set to allowed.
/// All other entries are kept unchanged.
moveit_msgs::msg::AllowedCollisionMatrix add_allowed_contacts(
  const moveit_msgs::msg::AllowedCollisionMatrix & current_acm,
  const std::vector<SceneObjectFromFile> & scene_objects);

}  // namespace ultrasound_scan_execution

#endif  // ULTRASOUND_SCAN_EXECUTION__PLANNING_SCENE_LOADER_HPP_
