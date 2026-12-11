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

// Unit tests for the planning scene loader: YAML parsing (boxes and meshes), error messages,
// the shape description for the log and the allowed collision matrix helper. They run without
// ROS nodes and without move_group. The mesh tests write small binary STL files (a list of
// triangles) into the temporary folder of gtest.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "moveit/collision_detection/collision_matrix.h"
#include "moveit_msgs/msg/allowed_collision_matrix.hpp"
#include "ultrasound_scan_execution/planning_scene_loader.hpp"

using ultrasound_scan_execution::add_allowed_contacts;
using ultrasound_scan_execution::describe_shape;
using ultrasound_scan_execution::load_scene_objects_from_yaml;
using ultrasound_scan_execution::parse_scene_objects_yaml;
using ultrasound_scan_execution::SceneObjectFromFile;

namespace
{

/// Name used instead of a file path in the error messages of the text based tests.
const char kSourceName[] = "test_scene.yaml";

/// A valid scene with two objects; the second one has no allowed_contact_links.
const char kValidSceneYaml[] =
  R"(
frame_id: panda_link0
collision_objects:
  - id: table
    shape: box
    size_m: [1.2, 1.1, 0.75]
    position_m: [0.3, 0.1, -0.375]
    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
    allowed_contact_links: [panda_link0, panda_link1]
  - id: phantom
    shape: box
    size_m: [0.19, 0.26, 0.125]
    position_m: [0.5, 0.0, 0.0625]
    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
)";

/// Return a scene text with one object whose lines (after the id) are given by `object_lines`.
/// Every line of `object_lines` must already be indented by four spaces.
std::string scene_with_one_object(const std::string & object_lines)
{
  return "frame_id: panda_link0\ncollision_objects:\n  - id: box_under_test\n" + object_lines;
}

/// The lines of a valid object (without id), used as the base of the error cases.
const char kValidObjectLines[] =
  "    shape: box\n"
  "    size_m: [0.1, 0.2, 0.3]\n"
  "    position_m: [0.0, 0.0, 0.0]\n"
  "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n";

/// Parse the text and return the message of the std::runtime_error it throws.
/// Fails the test (and returns "") if nothing or another exception type is thrown.
/// `mesh_directory` is passed on to the parser (needed by the tests with a relative mesh_file).
std::string parse_error_message(
  const std::string & yaml_text, const std::string & mesh_directory = "")
{
  try {
    parse_scene_objects_yaml(yaml_text, kSourceName, mesh_directory);
  } catch (const std::runtime_error & error) {
    return error.what();
  } catch (...) {
    ADD_FAILURE() << "threw something other than std::runtime_error";
    return "";
  }
  ADD_FAILURE() << "did not throw for:\n" << yaml_text;
  return "";
}

/// Return true if `text` contains `part`.
bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

/// Build an ACM message that holds the entries panda_link0 and panda_link1, with the pair
/// (panda_link0, panda_link1) allowed, written like MoveIt does (symmetric, with the diagonal).
moveit_msgs::msg::AllowedCollisionMatrix make_two_link_acm()
{
  moveit_msgs::msg::AllowedCollisionMatrix acm;
  acm.entry_names = {"panda_link0", "panda_link1"};
  moveit_msgs::msg::AllowedCollisionEntry link0_row;
  link0_row.enabled = {false, true};
  moveit_msgs::msg::AllowedCollisionEntry link1_row;
  link1_row.enabled = {true, false};
  acm.entry_values = {link0_row, link1_row};
  return acm;
}

/// Return true if the matrix has an entry for the pair and that entry says "always allowed".
bool is_pair_allowed(
  const collision_detection::AllowedCollisionMatrix & matrix, const std::string & first_name,
  const std::string & second_name)
{
  collision_detection::AllowedCollision::Type type = collision_detection::AllowedCollision::NEVER;
  return matrix.getEntry(first_name, second_name, type) &&
         type == collision_detection::AllowedCollision::ALWAYS;
}

/// Return a SceneObjectFromFile with the given id and allowed contact links (shape is irrelevant
/// for the ACM helper).
SceneObjectFromFile make_scene_object(
  const std::string & id, const std::vector<std::string> & allowed_contact_links)
{
  SceneObjectFromFile scene_object;
  scene_object.collision_object.id = id;
  scene_object.allowed_contact_links = allowed_contact_links;
  return scene_object;
}

/// Return the full path of a file called `file_name` in gtest's temporary folder.
std::string temp_file_path(const std::string & file_name)
{
  return testing::TempDir() + file_name;
}

/// Write `bytes` to the file at `path` (binary, replaces an existing file).
void write_file_bytes(const std::string & path, const std::string & bytes)
{
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(file.is_open()) << "cannot write " << path;
  file.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

/// Append the 4 bytes of a little-endian float32 to `bytes`.
void append_float32(std::string & bytes, float value)
{
  char raw[sizeof(float)];
  std::memcpy(raw, &value, sizeof(float));
  bytes.append(raw, sizeof(float));
}

/// Return the bytes of a binary STL file with a box of the given edge lengths, centred on the
/// origin, from 12 triangles (2 per face). Binary STL layout: an 80 byte header (it must not
/// start with "solid", or readers take the file for text), a uint32 triangle count, then per
/// triangle a normal (3 float32), 3 vertices (9 float32) and a uint16 of 0. The normals are
/// written as zero, the reader computes its own.
std::string binary_stl_box_bytes(const std::array<float, 3> & edge_lengths)
{
  // Corner number c has x = bit 0, y = bit 1, z = bit 2 of c (0 = low side, 1 = high side).
  const int triangle_corners[12][3] = {
    {0, 2, 6}, {0, 6, 4}, {1, 3, 7}, {1, 7, 5}, {0, 1, 5}, {0, 5, 4},
    {2, 3, 7}, {2, 7, 6}, {0, 1, 3}, {0, 3, 2}, {4, 5, 7}, {4, 7, 6}};

  std::string bytes = "generated by test_planning_scene_loader";
  bytes.resize(80, ' ');
  const std::uint32_t triangle_count = 12;
  bytes.append(reinterpret_cast<const char *>(&triangle_count), sizeof(triangle_count));
  for (const auto & triangle : triangle_corners) {
    for (int component = 0; component < 3; ++component) {
      append_float32(bytes, 0.0f);  // normal
    }
    for (const int corner : triangle) {
      for (int axis = 0; axis < 3; ++axis) {
        const float half_length = edge_lengths[axis] / 2.0f;
        append_float32(bytes, ((corner >> axis) & 1) ? half_length : -half_length);
      }
    }
    bytes.append(2, '\0');  // attribute byte count
  }
  return bytes;
}

/// Return the extent of a mesh: largest minus smallest vertex coordinate, along x, y and z.
std::array<double, 3> mesh_extent(const shape_msgs::msg::Mesh & mesh)
{
  std::array<double, 3> lowest = {1e9, 1e9, 1e9};
  std::array<double, 3> highest = {-1e9, -1e9, -1e9};
  for (const auto & vertex : mesh.vertices) {
    const std::array<double, 3> coordinates = {vertex.x, vertex.y, vertex.z};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      lowest[axis] = std::min(lowest[axis], coordinates[axis]);
      highest[axis] = std::max(highest[axis], coordinates[axis]);
    }
  }
  return {highest[0] - lowest[0], highest[1] - lowest[1], highest[2] - lowest[2]};
}

/// A scene text with one mesh object (id 'mesh_under_test'); `extra_lines` is added after the
/// mesh_file line and must be indented by four spaces. Pass "" for a valid object.
std::string scene_with_mesh(
  const std::string & mesh_file_line, const std::string & extra_lines = "")
{
  return "frame_id: panda_link0\ncollision_objects:\n  - id: mesh_under_test\n"
         "    shape: mesh\n" + mesh_file_line + extra_lines +
         "    position_m: [0.0, 0.0, 0.0]\n"
         "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n";
}

}  // namespace

// Test 1: a valid text gives the objects in file order with every field copied exactly.
TEST(PlanningSceneLoader, ValidTextGivesObjectsInOrderWithAllFields)
{
  const auto objects = parse_scene_objects_yaml(kValidSceneYaml, kSourceName);
  ASSERT_EQ(objects.size(), 2u);

  const auto & table = objects[0].collision_object;
  EXPECT_EQ(table.header.frame_id, "panda_link0");
  EXPECT_EQ(table.header.stamp.sec, 0);
  EXPECT_EQ(table.header.stamp.nanosec, 0u);
  EXPECT_EQ(table.id, "table");
  EXPECT_EQ(table.operation, moveit_msgs::msg::CollisionObject::ADD);
  ASSERT_EQ(table.primitives.size(), 1u);
  EXPECT_EQ(table.primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
  ASSERT_EQ(table.primitives[0].dimensions.size(), 3u);
  EXPECT_EQ(table.primitives[0].dimensions[0], 1.2);
  EXPECT_EQ(table.primitives[0].dimensions[1], 1.1);
  EXPECT_EQ(table.primitives[0].dimensions[2], 0.75);
  ASSERT_EQ(table.primitive_poses.size(), 1u);
  EXPECT_EQ(table.primitive_poses[0].position.x, 0.3);
  EXPECT_EQ(table.primitive_poses[0].position.y, 0.1);
  EXPECT_EQ(table.primitive_poses[0].position.z, -0.375);
  EXPECT_EQ(table.primitive_poses[0].orientation.x, 0.0);
  EXPECT_EQ(table.primitive_poses[0].orientation.y, 0.0);
  EXPECT_EQ(table.primitive_poses[0].orientation.z, 0.0);
  EXPECT_EQ(table.primitive_poses[0].orientation.w, 1.0);
  EXPECT_EQ(
    objects[0].allowed_contact_links, (std::vector<std::string>{"panda_link0", "panda_link1"}));

  EXPECT_EQ(objects[1].collision_object.id, "phantom");
  EXPECT_TRUE(objects[1].allowed_contact_links.empty());
}

// Test 2: a quaternion that is not of unit length is returned normalised.
TEST(PlanningSceneLoader, OrientationIsNormalised)
{
  const std::string text = scene_with_one_object(
    "    shape: box\n"
    "    size_m: [0.1, 0.2, 0.3]\n"
    "    position_m: [0.0, 0.0, 0.0]\n"
    "    orientation_xyzw: [0.0, 0.0, 0.0, 2.0]\n");
  const auto objects = parse_scene_objects_yaml(text, kSourceName);
  ASSERT_EQ(objects.size(), 1u);
  const auto & orientation = objects[0].collision_object.primitive_poses[0].orientation;
  EXPECT_NEAR(orientation.x, 0.0, 1e-12);
  EXPECT_NEAR(orientation.y, 0.0, 1e-12);
  EXPECT_NEAR(orientation.z, 0.0, 1e-12);
  EXPECT_NEAR(orientation.w, 1.0, 1e-12);
}

// Test 3: the installed scene file has the table top and phantom bottom at z = 0.
TEST(PlanningSceneLoader, ProjectSceneFileHasTableTopAndPhantomBottomAtZero)
{
  // PLANNING_SCENE_YAML_PATH is set in CMakeLists.txt to the file in ultrasound_scan_bringup.
  const auto objects = load_scene_objects_from_yaml(PLANNING_SCENE_YAML_PATH);
  ASSERT_EQ(objects.size(), 2u);
  EXPECT_EQ(objects[0].collision_object.id, "table");
  EXPECT_EQ(objects[1].collision_object.id, "phantom");

  const auto & table = objects[0].collision_object;
  const double table_top_z =
    table.primitive_poses[0].position.z + table.primitives[0].dimensions[2] / 2.0;
  EXPECT_NEAR(table_top_z, 0.0, 1e-9);

  const auto & phantom = objects[1].collision_object;
  const double phantom_bottom_z =
    phantom.primitive_poses[0].position.z - phantom.primitives[0].dimensions[2] / 2.0;
  EXPECT_NEAR(phantom_bottom_z, 0.0, 1e-9);

  // Both base links reach below the table top in MoveIt's collision shapes (see the YAML file).
  EXPECT_EQ(
    objects[0].allowed_contact_links,
    (std::vector<std::string>{"panda_link0", "panda_link1"}));
}

// Test 4: every kind of bad input throws std::runtime_error and the message names the problem.
TEST(PlanningSceneLoaderErrors, MissingFrameIdNamesTheKey)
{
  const std::string message = parse_error_message(
    "collision_objects:\n  - id: a\n" + std::string(kValidObjectLines));
  EXPECT_TRUE(contains(message, "frame_id")) << message;
  EXPECT_TRUE(contains(message, kSourceName)) << message;
}

TEST(PlanningSceneLoaderErrors, TopLevelNotAMapping)
{
  EXPECT_TRUE(contains(parse_error_message("- a\n- b\n"), "top level"));
}

TEST(PlanningSceneLoaderErrors, EmptyCollisionObjectsNamesTheKey)
{
  const std::string message = parse_error_message("frame_id: panda_link0\ncollision_objects: []\n");
  EXPECT_TRUE(contains(message, "collision_objects")) << message;
}

TEST(PlanningSceneLoaderErrors, CollisionObjectsNotAList)
{
  const std::string message =
    parse_error_message("frame_id: panda_link0\ncollision_objects: table\n");
  EXPECT_TRUE(contains(message, "collision_objects")) << message;
}

TEST(PlanningSceneLoaderErrors, MissingIdNamesTheKey)
{
  const std::string message = parse_error_message(
    "frame_id: panda_link0\ncollision_objects:\n" + std::string("  - shape: box\n") +
    "    size_m: [0.1, 0.2, 0.3]\n");
  EXPECT_TRUE(contains(message, "'id'")) << message;
  EXPECT_TRUE(contains(message, "collision_objects[0]")) << message;
}

TEST(PlanningSceneLoaderErrors, DuplicateIdNamesTheId)
{
  const std::string message = parse_error_message(
    "frame_id: panda_link0\ncollision_objects:\n"
    "  - id: table\n" + std::string(kValidObjectLines) +
    "  - id: table\n" + std::string(kValidObjectLines));
  EXPECT_TRUE(contains(message, "duplicate id")) << message;
  EXPECT_TRUE(contains(message, "table")) << message;
}

TEST(PlanningSceneLoaderErrors, UnsupportedShapeListsSupportedShapes)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: sphere\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "shape")) << message;
  EXPECT_TRUE(contains(message, "box")) << message;
}

TEST(PlanningSceneLoaderErrors, SizeWithTwoValues)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.2]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "size_m")) << message;
  EXPECT_TRUE(contains(message, "box_under_test")) << message;
}

TEST(PlanningSceneLoaderErrors, SizeWithZero)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.0, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "size_m")) << message;
}

TEST(PlanningSceneLoaderErrors, SizeWithNegativeValue)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, -0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "size_m")) << message;
}

TEST(PlanningSceneLoaderErrors, OrientationAllZero)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 0.0]\n"));
  EXPECT_TRUE(contains(message, "orientation_xyzw")) << message;
}

TEST(PlanningSceneLoaderErrors, OrientationWithThreeValues)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "orientation_xyzw")) << message;
}

TEST(PlanningSceneLoaderErrors, NanInPosition)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, .nan, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "position_m")) << message;
}

TEST(PlanningSceneLoaderErrors, InfInSize)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, .inf, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "size_m")) << message;
}

TEST(PlanningSceneLoaderErrors, NonNumberInPosition)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, abc, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "position_m")) << message;
}

TEST(PlanningSceneLoaderErrors, UnknownKeyIsNamed)
{
  // "size" instead of "size_m": a typo that must not be ignored.
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: box\n"
      "    size: [0.1, 0.2, 0.3]\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "'size'")) << message;
  EXPECT_TRUE(contains(message, "unknown key")) << message;
}

TEST(PlanningSceneLoaderErrors, AllowedContactLinksAsStringNotList)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      std::string(kValidObjectLines) +
      "    allowed_contact_links: panda_link0\n"));
  EXPECT_TRUE(contains(message, "allowed_contact_links")) << message;
}

TEST(PlanningSceneLoaderErrors, AllowedContactLinksWithEmptyName)
{
  const std::string message = parse_error_message(
    scene_with_one_object(std::string(kValidObjectLines) + "    allowed_contact_links: [\"\"]\n"));
  EXPECT_TRUE(contains(message, "allowed_contact_links")) << message;
}

TEST(PlanningSceneLoaderErrors, NonExistentFileNamesThePath)
{
  const std::string missing_path = "/this/path/does/not/exist/planning_scene.yaml";
  try {
    load_scene_objects_from_yaml(missing_path);
    FAIL() << "did not throw";
  } catch (const std::runtime_error & error) {
    EXPECT_TRUE(contains(error.what(), missing_path)) << error.what();
  }
}

TEST(PlanningSceneLoaderErrors, InvalidYamlSyntaxNamesTheSource)
{
  const std::string message = parse_error_message("frame_id: [panda_link0\ncollision_objects: {\n");
  EXPECT_TRUE(contains(message, kSourceName)) << message;
  EXPECT_TRUE(contains(message, "invalid YAML")) << message;
}

// Test 5: add_allowed_contacts sets the new pairs and keeps the existing ones.
TEST(AddAllowedContacts, NewPairIsAllowedAndOtherEntriesAreKept)
{
  const auto updated_message = add_allowed_contacts(
    make_two_link_acm(), {make_scene_object("table", {"panda_link0"})});
  const collision_detection::AllowedCollisionMatrix updated_acm(updated_message);

  EXPECT_TRUE(is_pair_allowed(updated_acm, "table", "panda_link0"));
  EXPECT_TRUE(is_pair_allowed(updated_acm, "panda_link0", "table"));  // the matrix is symmetric
  EXPECT_TRUE(is_pair_allowed(updated_acm, "panda_link0", "panda_link1"));
  // The pair (table, panda_link1) was never allowed.
  EXPECT_FALSE(is_pair_allowed(updated_acm, "table", "panda_link1"));
}

// Test 6: without allowed links the matrix content stays the same.
TEST(AddAllowedContacts, NoAllowedLinksLeavesMatrixContentUnchanged)
{
  const auto original_message = make_two_link_acm();
  const auto updated_message = add_allowed_contacts(
    original_message, {make_scene_object("phantom", {})});

  const collision_detection::AllowedCollisionMatrix original_acm(original_message);
  const collision_detection::AllowedCollisionMatrix updated_acm(updated_message);

  std::vector<std::string> original_names;
  std::vector<std::string> updated_names;
  original_acm.getAllEntryNames(original_names);
  updated_acm.getAllEntryNames(updated_names);
  EXPECT_EQ(original_names, updated_names);

  for (const std::string & first_name : original_names) {
    for (const std::string & second_name : original_names) {
      EXPECT_EQ(
        is_pair_allowed(original_acm, first_name, second_name),
        is_pair_allowed(updated_acm, first_name, second_name))
        << first_name << " / " << second_name;
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Meshes (shape mesh, read from a binary STL file)
// ---------------------------------------------------------------------------------------------

// Test 7: a scene file with a table (box) and a mesh, YAML and STL in the same folder, relative
// mesh_file: the mesh object has one mesh with 12 triangles, the pose as given, no primitives.
TEST(PlanningSceneLoaderMesh, SceneFileWithTableAndMeshReadsRelativeMeshFile)
{
  const std::array<float, 3> edge_lengths = {0.19f, 0.26f, 0.125f};
  write_file_bytes(temp_file_path("scene_test_phantom.stl"), binary_stl_box_bytes(edge_lengths));
  write_file_bytes(
    temp_file_path("scene_with_mesh.yaml"),
    "frame_id: panda_link0\n"
    "collision_objects:\n"
    "  - id: table\n"
    "    shape: box\n"
    "    size_m: [1.2, 1.1, 0.75]\n"
    "    position_m: [0.3, 0.1, -0.375]\n"
    "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"
    "    allowed_contact_links: [panda_link0]\n"
    "  - id: phantom\n"
    "    shape: mesh\n"
    "    mesh_file: scene_test_phantom.stl\n"
    "    position_m: [0.5, 0.0, 0.0125]\n"
    "    orientation_xyzw: [0.0, 0.0, 0.0, 2.0]\n"
    "    allowed_contact_links: []\n");

  const auto objects = load_scene_objects_from_yaml(temp_file_path("scene_with_mesh.yaml"));
  ASSERT_EQ(objects.size(), 2u);

  // The table is still a box.
  const auto & table = objects[0].collision_object;
  EXPECT_EQ(table.primitives.size(), 1u);
  EXPECT_EQ(table.primitive_poses.size(), 1u);
  EXPECT_TRUE(table.meshes.empty());
  EXPECT_TRUE(table.mesh_poses.empty());

  const auto & phantom = objects[1].collision_object;
  EXPECT_EQ(phantom.id, "phantom");
  EXPECT_EQ(phantom.header.frame_id, "panda_link0");
  EXPECT_EQ(phantom.operation, moveit_msgs::msg::CollisionObject::ADD);
  EXPECT_TRUE(phantom.primitives.empty());
  EXPECT_TRUE(phantom.primitive_poses.empty());
  ASSERT_EQ(phantom.meshes.size(), 1u);
  ASSERT_EQ(phantom.mesh_poses.size(), 1u);
  EXPECT_EQ(phantom.meshes[0].triangles.size(), 12u);
  EXPECT_EQ(phantom.meshes[0].vertices.size(), 8u);

  const auto extent = mesh_extent(phantom.meshes[0]);
  EXPECT_NEAR(extent[0], 0.19, 1e-6);
  EXPECT_NEAR(extent[1], 0.26, 1e-6);
  EXPECT_NEAR(extent[2], 0.125, 1e-6);

  const auto & pose = phantom.mesh_poses[0];
  EXPECT_EQ(pose.position.x, 0.5);
  EXPECT_EQ(pose.position.y, 0.0);
  EXPECT_EQ(pose.position.z, 0.0125);
  // The quaternion (0, 0, 0, 2) is normalised to (0, 0, 0, 1).
  EXPECT_NEAR(pose.orientation.x, 0.0, 1e-12);
  EXPECT_NEAR(pose.orientation.y, 0.0, 1e-12);
  EXPECT_NEAR(pose.orientation.z, 0.0, 1e-12);
  EXPECT_NEAR(pose.orientation.w, 1.0, 1e-12);
  EXPECT_TRUE(objects[1].allowed_contact_links.empty());
}

// Test 8: an absolute mesh_file is used as it is, whatever mesh_directory says.
TEST(PlanningSceneLoaderMesh, AbsoluteMeshFileIgnoresMeshDirectory)
{
  const std::string mesh_path = temp_file_path("absolute_test_phantom.stl");
  write_file_bytes(mesh_path, binary_stl_box_bytes({0.1f, 0.2f, 0.3f}));

  const auto objects = parse_scene_objects_yaml(
    scene_with_mesh("    mesh_file: " + mesh_path + "\n"), kSourceName,
    "/this/folder/does/not/exist");
  ASSERT_EQ(objects.size(), 1u);
  ASSERT_EQ(objects[0].collision_object.meshes.size(), 1u);
  EXPECT_EQ(objects[0].collision_object.meshes[0].triangles.size(), 12u);
}

// Test 9: the text version: a relative mesh_file starts from mesh_directory.
TEST(PlanningSceneLoaderMesh, RelativeMeshFileStartsFromMeshDirectory)
{
  write_file_bytes(temp_file_path("relative_test_phantom.stl"), binary_stl_box_bytes({1, 2, 3}));

  const auto objects = parse_scene_objects_yaml(
    scene_with_mesh("    mesh_file: relative_test_phantom.stl\n"), kSourceName,
    testing::TempDir());
  ASSERT_EQ(objects.size(), 1u);
  ASSERT_EQ(objects[0].collision_object.meshes.size(), 1u);
  const auto extent = mesh_extent(objects[0].collision_object.meshes[0]);
  EXPECT_NEAR(extent[0], 1.0, 1e-6);
  EXPECT_NEAR(extent[1], 2.0, 1e-6);
  EXPECT_NEAR(extent[2], 3.0, 1e-6);
}

// Test 10: every error case names the key and the object id; a file problem also names the path.
TEST(PlanningSceneLoaderMeshErrors, UnsupportedShapeListsBoxAndMesh)
{
  const std::string message = parse_error_message(
    scene_with_one_object(
      "    shape: sphere\n"
      "    size_m: [0.1, 0.2, 0.3]\n"
      "    position_m: [0.0, 0.0, 0.0]\n"
      "    orientation_xyzw: [0.0, 0.0, 0.0, 1.0]\n"));
  EXPECT_TRUE(contains(message, "key 'shape'")) << message;
  EXPECT_TRUE(contains(message, "box")) << message;
  EXPECT_TRUE(contains(message, "mesh")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, MeshWithoutMeshFile)
{
  const std::string message = parse_error_message(scene_with_mesh(""));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, EmptyMeshFile)
{
  const std::string message = parse_error_message(scene_with_mesh("    mesh_file: \"\"\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, MeshFileGivenForABox)
{
  const std::string message = parse_error_message(
    scene_with_one_object(std::string(kValidObjectLines) + "    mesh_file: phantom.stl\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "box_under_test")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, SizeGivenForAMesh)
{
  const std::string message = parse_error_message(
    scene_with_mesh("    mesh_file: phantom.stl\n", "    size_m: [0.1, 0.2, 0.3]\n"));
  EXPECT_TRUE(contains(message, "key 'size_m'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, MeshFileThatDoesNotExistNamesTheFullPath)
{
  const std::string message = parse_error_message(
    scene_with_mesh("    mesh_file: no_such_file.stl\n"), "/this/folder/does/not/exist");
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, "/this/folder/does/not/exist/no_such_file.stl")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, TextFileIsNotAnStl)
{
  const std::string mesh_path = temp_file_path("text_not_stl.stl");
  write_file_bytes(mesh_path, "this is some text, not a mesh\n");
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
}

TEST(PlanningSceneLoaderMeshErrors, EmptyFileIsNotAnStl)
{
  const std::string mesh_path = temp_file_path("empty_not_stl.stl");
  write_file_bytes(mesh_path, "");
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
}

TEST(PlanningSceneLoaderMeshErrors, TruncatedFileIsNotAnStl)
{
  const std::string mesh_path = temp_file_path("truncated_not_stl.stl");
  // The header says 12 triangles, but only 5 and a half are there.
  write_file_bytes(mesh_path, binary_stl_box_bytes({1, 1, 1}).substr(0, 84 + 5 * 50 + 25));
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
}

TEST(PlanningSceneLoaderMeshErrors, FileWithoutTrianglesIsRefused)
{
  const std::string mesh_path = temp_file_path("no_triangles.stl");
  write_file_bytes(mesh_path, std::string(84, '\0'));  // header and a count of 0
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
}

TEST(PlanningSceneLoaderMeshErrors, CoordinateThatIsNotFiniteIsRefused)
{
  const std::string mesh_path = temp_file_path("not_finite.stl");
  std::string bytes = binary_stl_box_bytes({1, 1, 1});
  // Overwrite the x coordinate of the first vertex of the first triangle (after header 80 bytes,
  // count 4 bytes and the normal 12 bytes) with a quiet NaN.
  const float not_a_number = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(&bytes[84 + 12], &not_a_number, sizeof(float));
  write_file_bytes(mesh_path, bytes);
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
  EXPECT_TRUE(contains(message, "finite")) << message;
}

TEST(PlanningSceneLoaderMeshErrors, MeshInMillimetresIsRefused)
{
  const std::string mesh_path = temp_file_path("in_millimetres.stl");
  // The phantom 0.19 x 0.26 x 0.125 m written in millimetres: 190 x 260 x 125.
  write_file_bytes(mesh_path, binary_stl_box_bytes({190.0f, 260.0f, 125.0f}));
  const std::string message =
    parse_error_message(scene_with_mesh("    mesh_file: " + mesh_path + "\n"));
  EXPECT_TRUE(contains(message, "key 'mesh_file'")) << message;
  EXPECT_TRUE(contains(message, "mesh_under_test")) << message;
  EXPECT_TRUE(contains(message, mesh_path)) << message;
  EXPECT_TRUE(contains(message, "millimetres")) << message;
}

// Test 11: describe_shape for a box, a mesh and an object without a shape.
TEST(DescribeShape, BoxMeshAndNoShape)
{
  const auto table_objects = parse_scene_objects_yaml(kValidSceneYaml, kSourceName);
  EXPECT_EQ(describe_shape(table_objects[0].collision_object), "box 1.200 x 1.100 x 0.750 m");

  write_file_bytes(
    temp_file_path("describe_test_phantom.stl"), binary_stl_box_bytes({0.181f, 0.247f, 0.119f}));
  const auto mesh_objects = parse_scene_objects_yaml(
    scene_with_mesh("    mesh_file: describe_test_phantom.stl\n"), kSourceName,
    testing::TempDir());
  EXPECT_EQ(
    describe_shape(mesh_objects[0].collision_object),
    "mesh with 12 triangles, 0.181 x 0.247 x 0.119 m");

  EXPECT_EQ(describe_shape(moveit_msgs::msg::CollisionObject()), "no shape");
}
