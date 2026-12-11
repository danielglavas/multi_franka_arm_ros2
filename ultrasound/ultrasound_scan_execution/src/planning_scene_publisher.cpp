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

// Node planning_scene_publisher: reads the table and phantom from a YAML file and adds them to
// move_group's planning scene, once, then exits. The objects stay in move_group.
// It only changes the planning scene (a model of the world used for collision checks). It
// never sends a trajectory or any other command that moves the robot.
//
// Steps: read the file, ask move_group for its current allowed collision matrix
// (/get_planning_scene), add the allowed contacts of the file, and send one scene diff
// (/apply_planning_scene).

#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ultrasound_scan_execution/planning_scene_loader.hpp"

namespace
{

/// Names of the two move_group services this node calls.
constexpr char kGetPlanningSceneService[] = "/get_planning_scene";
constexpr char kApplyPlanningSceneService[] = "/apply_planning_scene";

/// Exit codes of the node.
constexpr int kExitSuccess = 0;
constexpr int kExitFailure = 1;

/// Convert a number of seconds to a duration for rclcpp's wait functions.
std::chrono::nanoseconds seconds_to_duration(double seconds)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(seconds));
}

/// Wait up to `timeout_s` seconds for a move_group service to appear.
/// Logs an info line while waiting and an error that says move_group must be running on timeout.
/// Returns true if the service is available.
template<typename ServiceT>
bool wait_for_move_group_service(
  const rclcpp::Node::SharedPtr & node, const typename rclcpp::Client<ServiceT>::SharedPtr & client,
  const std::string & service_name, double timeout_s)
{
  RCLCPP_INFO(
    node->get_logger(), "Waiting up to %.1f s for the service %s ...", timeout_s,
    service_name.c_str());
  if (!client->wait_for_service(seconds_to_duration(timeout_s))) {
    RCLCPP_ERROR(
      node->get_logger(),
      "Service %s is not available after %.1f s. move_group must be running "
      "(for example through probe_sim_moveit.launch.py).",
      service_name.c_str(), timeout_s);
    return false;
  }
  return true;
}

/// Send a service request and wait up to `timeout_s` seconds for the reply.
/// Returns the response, or nullptr (after logging an error) on timeout or when no reply arrives.
template<typename ServiceT>
typename ServiceT::Response::SharedPtr call_move_group_service(
  const rclcpp::Node::SharedPtr & node, const typename rclcpp::Client<ServiceT>::SharedPtr & client,
  const typename ServiceT::Request::SharedPtr & request, const std::string & service_name,
  double timeout_s)
{
  auto pending_response = client->async_send_request(request);
  const auto wait_result = rclcpp::spin_until_future_complete(
    node, pending_response, seconds_to_duration(timeout_s));
  if (wait_result != rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(
      node->get_logger(), "No reply from %s within %.1f s.", service_name.c_str(), timeout_s);
    return nullptr;
  }
  return pending_response.get();
}

/// Log one info line for an object that was added: id, shape, position, frame, contact links.
/// The position comes from the mesh pose for a mesh and from the primitive pose for a box (a
/// mesh object has no primitives, so primitives.front() must not be read for it).
void log_added_object(
  const rclcpp::Logger & logger,
  const ultrasound_scan_execution::SceneObjectFromFile & scene_object)
{
  const auto & collision_object = scene_object.collision_object;
  geometry_msgs::msg::Point position;  // stays (0, 0, 0) for an object without any pose
  if (!collision_object.mesh_poses.empty()) {
    position = collision_object.mesh_poses.front().position;
  } else if (!collision_object.primitive_poses.empty()) {
    position = collision_object.primitive_poses.front().position;
  }
  std::string contact_links;
  for (const std::string & link_name : scene_object.allowed_contact_links) {
    contact_links += (contact_links.empty() ? "" : ", ") + link_name;
  }
  RCLCPP_INFO(
    logger,
    "Added '%s': %s, position (%.3f, %.3f, %.3f) m in frame %s, "
    "allowed contact links: [%s]",
    collision_object.id.c_str(),
    ultrasound_scan_execution::describe_shape(collision_object).c_str(),
    position.x, position.y, position.z, collision_object.header.frame_id.c_str(),
    contact_links.c_str());
}

/// Run the whole job: read parameters and file, call the two services, report.
/// Returns the exit code of the process.
int add_scene_objects_to_move_group(const rclcpp::Node::SharedPtr & node)
{
  const rclcpp::Logger logger = node->get_logger();

  // Parameters. use_sim_time is declared by rclcpp itself, so it is not declared here.
  const std::string scene_file = node->declare_parameter<std::string>("scene_file", "");
  const double service_timeout_s = node->declare_parameter<double>("service_timeout_s", 30.0);
  if (scene_file.empty()) {
    RCLCPP_ERROR(logger, "parameter scene_file is not set");
    return kExitFailure;
  }
  if (!std::isfinite(service_timeout_s) || service_timeout_s <= 0.0) {
    RCLCPP_ERROR(
      logger, "parameter service_timeout_s must be a finite number greater than 0, but is %f",
      service_timeout_s);
    return kExitFailure;
  }

  // Read the file before waiting for anything, so a bad file fails at once.
  std::vector<ultrasound_scan_execution::SceneObjectFromFile> scene_objects;
  try {
    scene_objects = ultrasound_scan_execution::load_scene_objects_from_yaml(scene_file);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "%s", error.what());
    return kExitFailure;
  }

  auto get_scene_client =
    node->create_client<moveit_msgs::srv::GetPlanningScene>(kGetPlanningSceneService);
  auto apply_scene_client =
    node->create_client<moveit_msgs::srv::ApplyPlanningScene>(kApplyPlanningSceneService);
  if (!wait_for_move_group_service<moveit_msgs::srv::GetPlanningScene>(
      node, get_scene_client, kGetPlanningSceneService, service_timeout_s) ||
    !wait_for_move_group_service<moveit_msgs::srv::ApplyPlanningScene>(
      node, apply_scene_client, kApplyPlanningSceneService, service_timeout_s))
  {
    return kExitFailure;
  }

  // Read the current allowed collision matrix (ACM): the diff below sends the ACM back complete,
  // so it is correct whether move_group replaces or merges the matrix of a diff.
  auto get_scene_request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  get_scene_request->components.components =
    moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  const auto get_scene_response =
    call_move_group_service<moveit_msgs::srv::GetPlanningScene>(
    node, get_scene_client, get_scene_request, kGetPlanningSceneService, service_timeout_s);
  if (get_scene_response == nullptr) {
    return kExitFailure;
  }

  // One scene diff: the objects plus the completed ACM. robot_state is an empty diff, otherwise
  // the diff could reset the robot state of move_group.
  auto apply_scene_request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  moveit_msgs::msg::PlanningScene & scene_diff = apply_scene_request->scene;
  scene_diff.is_diff = true;
  scene_diff.robot_state.is_diff = true;
  for (const auto & scene_object : scene_objects) {
    scene_diff.world.collision_objects.push_back(scene_object.collision_object);
  }
  scene_diff.allowed_collision_matrix = ultrasound_scan_execution::add_allowed_contacts(
    get_scene_response->scene.allowed_collision_matrix, scene_objects);

  const auto apply_scene_response =
    call_move_group_service<moveit_msgs::srv::ApplyPlanningScene>(
    node, apply_scene_client, apply_scene_request, kApplyPlanningSceneService, service_timeout_s);
  if (apply_scene_response == nullptr) {
    return kExitFailure;
  }
  if (!apply_scene_response->success) {
    RCLCPP_ERROR(logger, "move_group rejected the planning scene (success is false).");
    return kExitFailure;
  }

  for (const auto & scene_object : scene_objects) {
    log_added_object(logger, scene_object);
  }
  return kExitSuccess;
}

}  // namespace

/// Start rclcpp, run the one-shot job in a node called planning_scene_publisher, and return its
/// exit code (0 = objects added, 1 = any failure).
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("planning_scene_publisher");
  const int exit_code = add_scene_objects_to_move_group(node);
  rclcpp::shutdown();
  return exit_code;
}
