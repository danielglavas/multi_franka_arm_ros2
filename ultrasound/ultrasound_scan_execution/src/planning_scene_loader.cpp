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

// Implements the planning scene YAML loader and the allowed collision matrix helper.
// The YAML is checked strictly: every problem becomes a std::runtime_error that names the file,
// the object and the key, because a silently wrong table or phantom would only show up later as
// a plan that collides with it.
// An object is either a box (primitive) or a mesh read from a binary STL file (a list of
// triangles, in metres).

#include "ultrasound_scan_execution/planning_scene_loader.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometric_shapes/mesh_operations.h"
#include "geometric_shapes/shape_messages.h"
#include "geometric_shapes/shape_operations.h"
#include "geometric_shapes/shapes.h"
#include "geometry_msgs/msg/pose.hpp"
#include "moveit/collision_detection/collision_matrix.h"
#include "moveit_msgs/msg/collision_object.hpp"
#include "shape_msgs/msg/mesh.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "yaml-cpp/yaml.h"

namespace ultrasound_scan_execution
{

namespace
{

/// Smallest accepted quaternion length. A shorter quaternion cannot be normalised reliably.
constexpr double kMinimumQuaternionNorm = 1e-6;

/// The two shapes the file may use. Both are named in the error message for any other shape.
constexpr char kBoxShape[] = "box";
constexpr char kMeshShape[] = "mesh";

/// A mesh larger than this along any axis is refused: a phantom or a table is never 10 m long,
/// so such a file is almost certainly in millimetres (a 0.26 m phantom would read as 260).
constexpr double kMaximumMeshExtentM = 10.0;

/// Keys that an object of the file may contain; anything else is reported as a likely typo.
const std::set<std::string> & known_object_keys()
{
  static const std::set<std::string> keys = {
    "id", "shape", "size_m", "mesh_file", "position_m", "orientation_xyzw",
    "allowed_contact_links"};
  return keys;
}

/// Where in the file the parser currently is; only used to build error messages.
struct ErrorContext
{
  std::string source_name;    // file path, or the name given to parse_scene_objects_yaml
  bool inside_object = false;
  std::size_t object_index = 0;
  std::string object_id;      // empty while the id is not read yet
};

/// Throw std::runtime_error whose message names the source, the object (if any), the key
/// and the problem, for example: "scene.yaml: collision_objects[1] (id 'table'): key 'size_m': ..."
[[noreturn]] void fail(
  const ErrorContext & context, const std::string & key,
  const std::string & problem)
{
  std::string message = context.source_name + ": ";
  if (context.inside_object) {
    message += "collision_objects[" + std::to_string(context.object_index) + "]";
    if (!context.object_id.empty()) {
      message += " (id '" + context.object_id + "')";
    }
    message += ": ";
  }
  throw std::runtime_error(message + "key '" + key + "': " + problem);
}

/// Return the node's text, or fail if it is not a scalar.
std::string read_scalar_text(
  const YAML::Node & node, const ErrorContext & context, const std::string & key)
{
  if (!node.IsScalar()) {
    fail(context, key, "must be a text value");
  }
  return node.Scalar();
}

/// Return the node as a non-empty string, or fail.
std::string read_nonempty_string(
  const YAML::Node & node, const ErrorContext & context, const std::string & key)
{
  const std::string text = read_scalar_text(node, context, key);
  if (text.empty()) {
    fail(context, key, "must not be empty");
  }
  return text;
}

/// Return the node as a list of exactly `expected_count` finite numbers, or fail.
/// yaml-cpp reads ".nan" and ".inf" as numbers, so finiteness is checked here.
std::vector<double> read_number_list(
  const YAML::Node & node, const ErrorContext & context, const std::string & key,
  std::size_t expected_count)
{
  if (!node.IsDefined()) {
    fail(context, key, "is missing");
  }
  if (!node.IsSequence() || node.size() != expected_count) {
    fail(context, key, "must be a list of " + std::to_string(expected_count) + " numbers");
  }
  std::vector<double> numbers;
  for (const YAML::Node & element : node) {
    double number = 0.0;
    try {
      number = element.as<double>();
    } catch (const YAML::Exception &) {
      fail(context, key, "contains '" + element.Scalar() + "', which is not a number");
    }
    if (!std::isfinite(number)) {
      fail(context, key, "contains '" + element.Scalar() + "', which is not a finite number");
    }
    numbers.push_back(number);
  }
  return numbers;
}

/// Read the optional allowed_contact_links list: missing gives an empty list.
std::vector<std::string> read_allowed_contact_links(
  const YAML::Node & object_node, const ErrorContext & context)
{
  const std::string key = "allowed_contact_links";
  const YAML::Node links_node = object_node[key];
  if (!links_node.IsDefined()) {
    return {};
  }
  if (!links_node.IsSequence()) {
    fail(context, key, "must be a list of link names (use [panda_link0], not panda_link0)");
  }
  std::vector<std::string> links;
  for (const YAML::Node & link_node : links_node) {
    links.push_back(read_nonempty_string(link_node, context, key));
  }
  return links;
}

/// Fail if the object has a key that is not in known_object_keys().
void require_only_known_keys(const YAML::Node & object_node, const ErrorContext & context)
{
  for (const auto & key_value : object_node) {
    const std::string key = read_scalar_text(key_value.first, context, "<key>");
    if (known_object_keys().count(key) == 0) {
      std::string known_list;
      for (const std::string & known_key : known_object_keys()) {
        known_list += (known_list.empty() ? "" : ", ") + known_key;
      }
      fail(context, key, "unknown key (known keys: " + known_list + ")");
    }
  }
}

/// Return the full path of a mesh file: an absolute `mesh_file` is kept as it is, a relative one
/// starts from `mesh_directory` (or from the working directory if that is empty).
std::string resolve_mesh_path(const std::string & mesh_file, const std::string & mesh_directory)
{
  const std::filesystem::path file_path(mesh_file);
  if (file_path.is_absolute() || mesh_directory.empty()) {
    return file_path.string();
  }
  return (std::filesystem::path(mesh_directory) / file_path).string();
}

/// Read the binary STL file at `mesh_path` and return it as a shape_msgs Mesh (metres).
/// Fails with key mesh_file if the file cannot be read, is not a valid STL, has no triangles,
/// has a coordinate that is not finite, or is larger than kMaximumMeshExtentM along an axis.
shape_msgs::msg::Mesh read_mesh_from_stl_file(
  const std::string & mesh_path, const ErrorContext & context)
{
  const std::string key = "mesh_file";
  std::ifstream mesh_stream(mesh_path, std::ios::binary);
  if (!mesh_stream.is_open()) {
    fail(context, key, "cannot read the mesh file '" + mesh_path + "'");
  }
  const std::vector<char> file_bytes(
    (std::istreambuf_iterator<char>(mesh_stream)), std::istreambuf_iterator<char>());
  if (mesh_stream.bad()) {
    fail(context, key, "error while reading the mesh file '" + mesh_path + "'");
  }
  if (file_bytes.empty()) {
    fail(context, key, "the mesh file '" + mesh_path + "' is empty, not a valid STL file");
  }

  // The hint "stl" tells the reader (Assimp) the format, so it needs no file name. It returns
  // nullptr for text, for a header without triangles and for a truncated file.
  const std::unique_ptr<shapes::Mesh> mesh(
    shapes::createMeshFromBinary(file_bytes.data(), file_bytes.size(), "stl"));
  if (mesh == nullptr || mesh->triangle_count == 0 || mesh->vertex_count == 0) {
    fail(
      context, key,
      "the mesh file '" + mesh_path + "' is not a valid binary STL file, or has no triangles");
  }

  // Smallest and largest coordinate along x, y and z.
  std::array<double, 3> lowest = {
    std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::infinity()};
  std::array<double, 3> highest = {
    -std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity()};
  for (unsigned int vertex = 0; vertex < mesh->vertex_count; ++vertex) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const double coordinate = mesh->vertices[3 * vertex + axis];
      if (!std::isfinite(coordinate)) {
        fail(
          context, key,
          "the mesh file '" + mesh_path + "' has a coordinate that is not a finite number");
      }
      lowest[axis] = std::min(lowest[axis], coordinate);
      highest[axis] = std::max(highest[axis], coordinate);
    }
  }
  const char axis_names[] = {'x', 'y', 'z'};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double extent = highest[axis] - lowest[axis];
    if (extent > kMaximumMeshExtentM) {
      fail(
        context, key,
        "the mesh file '" + mesh_path + "' is " + std::to_string(extent) + " m large along " +
        axis_names[axis] + ", more than " + std::to_string(kMaximumMeshExtentM) +
        " m. The file is probably in millimetres, but STL files here must be in metres");
    }
  }

  shapes::ShapeMsg shape_message;
  if (!shapes::constructMsgFromShape(mesh.get(), shape_message)) {
    fail(context, key, "cannot convert the mesh file '" + mesh_path + "' to a ROS message");
  }
  return boost::get<shape_msgs::msg::Mesh>(shape_message);
}

/// Build the collision object and contact link list of one entry of collision_objects.
/// `used_ids` maps the ids read so far to their index, to detect duplicates.
/// `mesh_directory` is where a relative mesh_file starts from.
SceneObjectFromFile parse_one_object(
  const YAML::Node & object_node, const std::string & frame_id, ErrorContext context,
  std::map<std::string, std::size_t> & used_ids, const std::string & mesh_directory)
{
  context.inside_object = true;
  if (!object_node.IsMap()) {
    fail(context, "<object>", "each entry of collision_objects must be a mapping of keys");
  }

  // id first, so that all later messages can name the object.
  const YAML::Node id_node = object_node["id"];
  if (!id_node.IsDefined()) {
    fail(context, "id", "is missing");
  }
  const std::string object_id = read_nonempty_string(id_node, context, "id");
  context.object_id = object_id;
  const auto earlier = used_ids.find(object_id);
  if (earlier != used_ids.end()) {
    fail(
      context, "id", "duplicate id, already used by collision_objects[" +
      std::to_string(earlier->second) + "]");
  }
  used_ids[object_id] = context.object_index;

  require_only_known_keys(object_node, context);

  const YAML::Node shape_node = object_node["shape"];
  const std::string shape =
    shape_node.IsDefined() ? read_scalar_text(shape_node, context, "shape") : "";
  if (shape != kBoxShape && shape != kMeshShape) {
    fail(
      context, "shape",
      std::string("must be one of the supported shapes: ") + kBoxShape + ", " + kMeshShape);
  }
  const bool is_mesh = (shape == kMeshShape);

  // size_m belongs to a box, mesh_file to a mesh; the other one is a mistake, not ignored.
  std::vector<double> size_m;
  std::string mesh_file;
  if (is_mesh) {
    if (object_node["size_m"].IsDefined()) {
      fail(context, "size_m", "belongs to shape box only; a mesh gets its size from mesh_file");
    }
    if (!object_node["mesh_file"].IsDefined()) {
      fail(context, "mesh_file", "is missing (a mesh needs the path of a binary STL file)");
    }
    mesh_file = read_nonempty_string(object_node["mesh_file"], context, "mesh_file");
  } else {
    if (object_node["mesh_file"].IsDefined()) {
      fail(context, "mesh_file", "belongs to shape mesh only; a box gets its size from size_m");
    }
    size_m = read_number_list(object_node["size_m"], context, "size_m", 3);
    for (const double edge_length : size_m) {
      if (edge_length <= 0.0) {
        fail(context, "size_m", "every edge length must be greater than 0 (metres)");
      }
    }
  }
  const std::vector<double> position_m = read_number_list(
    object_node["position_m"], context, "position_m", 3);
  const std::vector<double> orientation = read_number_list(
    object_node["orientation_xyzw"], context, "orientation_xyzw", 4);

  // Normalise: q / |q| with |q| = sqrt(x^2 + y^2 + z^2 + w^2), so MoveIt gets a unit quaternion.
  const double norm = std::sqrt(
    orientation[0] * orientation[0] + orientation[1] * orientation[1] +
    orientation[2] * orientation[2] + orientation[3] * orientation[3]);
  if (norm < kMinimumQuaternionNorm) {
    fail(context, "orientation_xyzw", "must not be (almost) all zero, cannot be normalised");
  }

  SceneObjectFromFile scene_object;
  scene_object.allowed_contact_links = read_allowed_contact_links(object_node, context);

  moveit_msgs::msg::CollisionObject & collision_object = scene_object.collision_object;
  collision_object.header.frame_id = frame_id;
  collision_object.id = object_id;
  collision_object.operation = moveit_msgs::msg::CollisionObject::ADD;

  geometry_msgs::msg::Pose pose;
  pose.position.x = position_m[0];
  pose.position.y = position_m[1];
  pose.position.z = position_m[2];
  pose.orientation.x = orientation[0] / norm;
  pose.orientation.y = orientation[1] / norm;
  pose.orientation.z = orientation[2] / norm;
  pose.orientation.w = orientation[3] / norm;

  if (is_mesh) {
    // The pose places the mesh's own origin; the vertices stay as they are in the file.
    collision_object.meshes.push_back(
      read_mesh_from_stl_file(resolve_mesh_path(mesh_file, mesh_directory), context));
    collision_object.mesh_poses.push_back(pose);
  } else {
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {size_m[0], size_m[1], size_m[2]};
    collision_object.primitives.push_back(box);
    collision_object.primitive_poses.push_back(pose);
  }

  return scene_object;
}

}  // namespace

std::vector<SceneObjectFromFile> parse_scene_objects_yaml(
  const std::string & yaml_text, const std::string & source_name,
  const std::string & mesh_directory)
{
  ErrorContext context;
  context.source_name = source_name;

  YAML::Node root;
  try {
    root = YAML::Load(yaml_text);
  } catch (const YAML::Exception & error) {
    throw std::runtime_error(source_name + ": invalid YAML syntax: " + error.what());
  }
  if (!root.IsMap()) {
    throw std::runtime_error(source_name + ": the top level must be a mapping of keys");
  }

  const YAML::Node frame_node = root["frame_id"];
  if (!frame_node.IsDefined()) {
    fail(context, "frame_id", "is missing");
  }
  const std::string frame_id = read_nonempty_string(frame_node, context, "frame_id");

  const YAML::Node objects_node = root["collision_objects"];
  if (!objects_node.IsDefined()) {
    fail(context, "collision_objects", "is missing");
  }
  if (!objects_node.IsSequence()) {
    fail(context, "collision_objects", "must be a list of objects");
  }
  if (objects_node.size() == 0) {
    fail(context, "collision_objects", "must contain at least one object");
  }

  std::vector<SceneObjectFromFile> scene_objects;
  std::map<std::string, std::size_t> used_ids;
  for (std::size_t index = 0; index < objects_node.size(); ++index) {
    context.object_index = index;
    scene_objects.push_back(
      parse_one_object(objects_node[index], frame_id, context, used_ids, mesh_directory));
  }
  return scene_objects;
}

std::string describe_shape(const moveit_msgs::msg::CollisionObject & collision_object)
{
  char text[160];
  if (!collision_object.primitives.empty() &&
    collision_object.primitives.front().type == shape_msgs::msg::SolidPrimitive::BOX &&
    collision_object.primitives.front().dimensions.size() >= 3)
  {
    const auto & dimensions = collision_object.primitives.front().dimensions;
    std::snprintf(
      text, sizeof(text), "box %.3f x %.3f x %.3f m", dimensions[0], dimensions[1], dimensions[2]);
    return text;
  }
  if (!collision_object.meshes.empty()) {
    const shape_msgs::msg::Mesh & mesh = collision_object.meshes.front();
    // Extent along each axis = largest minus smallest coordinate of the vertices.
    // A mesh without vertices has extent 0 (lowest and highest stay equal).
    std::array<double, 3> lowest = {0.0, 0.0, 0.0};
    std::array<double, 3> highest = {0.0, 0.0, 0.0};
    if (!mesh.vertices.empty()) {
      lowest = {mesh.vertices[0].x, mesh.vertices[0].y, mesh.vertices[0].z};
      highest = lowest;
    }
    for (const geometry_msgs::msg::Point & vertex : mesh.vertices) {
      const std::array<double, 3> coordinates = {vertex.x, vertex.y, vertex.z};
      for (std::size_t axis = 0; axis < 3; ++axis) {
        lowest[axis] = std::min(lowest[axis], coordinates[axis]);
        highest[axis] = std::max(highest[axis], coordinates[axis]);
      }
    }
    std::snprintf(
      text, sizeof(text), "mesh with %zu triangles, %.3f x %.3f x %.3f m", mesh.triangles.size(),
      highest[0] - lowest[0], highest[1] - lowest[1], highest[2] - lowest[2]);
    return text;
  }
  return "no shape";
}

std::vector<SceneObjectFromFile> load_scene_objects_from_yaml(const std::string & scene_file_path)
{
  std::ifstream scene_file(scene_file_path);
  if (!scene_file.is_open()) {
    throw std::runtime_error("cannot read the scene file '" + scene_file_path + "'");
  }
  const std::string yaml_text(
    (std::istreambuf_iterator<char>(scene_file)), std::istreambuf_iterator<char>());
  if (scene_file.bad()) {
    throw std::runtime_error("error while reading the scene file '" + scene_file_path + "'");
  }
  // A relative mesh_file starts from the folder of the scene file, so the folder can be moved.
  const std::string scene_directory =
    std::filesystem::path(scene_file_path).parent_path().string();
  return parse_scene_objects_yaml(yaml_text, scene_file_path, scene_directory);
}

moveit_msgs::msg::AllowedCollisionMatrix add_allowed_contacts(
  const moveit_msgs::msg::AllowedCollisionMatrix & current_acm,
  const std::vector<SceneObjectFromFile> & scene_objects)
{
  // MoveIt's own class does the bookkeeping of the symmetric matrix; setEntry adds the names
  // that are not in the matrix yet (the new objects) and keeps every other entry unchanged.
  collision_detection::AllowedCollisionMatrix matrix(current_acm);
  for (const SceneObjectFromFile & scene_object : scene_objects) {
    for (const std::string & link_name : scene_object.allowed_contact_links) {
      matrix.setEntry(scene_object.collision_object.id, link_name, true);
    }
  }
  moveit_msgs::msg::AllowedCollisionMatrix updated_acm;
  matrix.getMessage(updated_acm);
  return updated_acm;
}

}  // namespace ultrasound_scan_execution
