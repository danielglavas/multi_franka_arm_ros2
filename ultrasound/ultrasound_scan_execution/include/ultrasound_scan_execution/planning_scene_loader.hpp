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
/// Each CollisionObject has header.frame_id = the file's frame_id, id, operation = ADD, and
/// pose = position_m (metres) with orientation_xyzw (normalised). Leaves header.stamp zero.
///   shape box:  one SolidPrimitive BOX with dimensions = size_m (metres) and its pose in
///               primitives / primitive_poses.
///   shape mesh: one shape_msgs Mesh read from the binary STL file `mesh_file` (metres) and its
///               pose in meshes / mesh_poses. position_m is where the mesh's own origin goes.
///               A relative `mesh_file` starts from the folder of the scene file.
/// Throws std::runtime_error on any problem; the message names the file, the object
/// (index and id if known) and the key.
std::vector<SceneObjectFromFile> load_scene_objects_from_yaml(const std::string & scene_file_path);

/// Same, from YAML text instead of a file (used by the file version and by the tests).
/// `source_name` is used in error messages in place of the file path.
/// `mesh_directory` is the folder that a relative `mesh_file` starts from; an absolute
/// `mesh_file` is used as it is. With an empty `mesh_directory` a relative path starts from the
/// current working directory.
std::vector<SceneObjectFromFile> parse_scene_objects_yaml(
  const std::string & yaml_text, const std::string & source_name,
  const std::string & mesh_directory = "");

/// Describe the shape of a collision object in one short text for the log, for example
/// "box 1.200 x 1.200 x 0.750 m", or "mesh with 84 triangles, 0.181 x 0.247 x 0.119 m" (extent
/// of the vertices along x, y and z), or "no shape" if it has neither a box nor a mesh.
std::string describe_shape(const moveit_msgs::msg::CollisionObject & collision_object);

/// Return `current_acm` with every (object id, allowed contact link) pair set to allowed.
/// All other entries are kept unchanged.
moveit_msgs::msg::AllowedCollisionMatrix add_allowed_contacts(
  const moveit_msgs::msg::AllowedCollisionMatrix & current_acm,
  const std::vector<SceneObjectFromFile> & scene_objects);

}  // namespace ultrasound_scan_execution

#endif  // ULTRASOUND_SCAN_EXECUTION__PLANNING_SCENE_LOADER_HPP_
