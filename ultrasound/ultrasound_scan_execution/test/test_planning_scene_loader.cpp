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

// Unit tests for the planning scene loader: YAML parsing, error messages and the allowed
// collision matrix helper. They run without ROS nodes and without move_group.

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "moveit/collision_detection/collision_matrix.h"
#include "moveit_msgs/msg/allowed_collision_matrix.hpp"
#include "ultrasound_scan_execution/planning_scene_loader.hpp"

using ultrasound_scan_execution::add_allowed_contacts;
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
std::string parse_error_message(const std::string & yaml_text)
{
  try {
    parse_scene_objects_yaml(yaml_text, kSourceName);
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
