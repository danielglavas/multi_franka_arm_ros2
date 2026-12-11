# Copyright 2026 Daniel Glavas
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Build file of ultrasound_scan_bringup: installs the launch files, generates the MuJoCo phantom
# scenes and MoveIt's phantom meshes and planning scenes, and runs the launch file and scene tests.
cmake_minimum_required(VERSION 3.8)
project(ultrasound_scan_bringup)

find_package(ament_cmake REQUIRED)
find_package(ultrasound_probe_description REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Launch files, YAML configuration, SRDF xacro and RViz configuration end up in
# share/ultrasound_scan_bringup/<folder>.
install(DIRECTORY launch config srdf rviz DESTINATION share/${PROJECT_NAME})

# The MuJoCo scenes with the synthetic phantom (one per shape) are generated at build time and
# not committed: each one includes panda_probe.xml by its absolute path, which only exists on
# the machine that builds. The inputs are the probe scene and model of ultrasound_probe_description
# (already installed, because this package depends on it) and the node's parameter file.
# ultrasound_probe_description_DIR is .../share/ultrasound_probe_description/cmake, so its MuJoCo
# folder is ../mujoco from there.
set(PROBE_MUJOCO_DIRECTORY "${ultrasound_probe_description_DIR}/../mujoco")
set(PHANTOM_SCENE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/mujoco")
set(PHANTOM_GENERATOR_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_phantom_scenes.py")
set(SYNTHETIC_SURFACE_YAML "${CMAKE_CURRENT_SOURCE_DIR}/config/synthetic_surface.yaml")
set(PHANTOM_SHAPES plane cylinder ellipsoid_cap arched_block)
# MoveIt's phantom: per shape a mesh phantom_<shape>.stl and a planning scene
# planning_scene_<shape>.yaml, made from the template config/planning_scene.yaml. They end up in
# share/ultrasound_scan_bringup/planning_scenes, where the launch file finds them.
set(PLANNING_SCENE_TEMPLATE_YAML "${CMAKE_CURRENT_SOURCE_DIR}/config/planning_scene.yaml")
set(PLANNING_SCENE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/planning_scenes")
set(PHANTOM_SCENE_FILES "")
set(PLANNING_SCENE_FILES "")
foreach(PHANTOM_SHAPE ${PHANTOM_SHAPES})
  list(APPEND PHANTOM_SCENE_FILES "${PHANTOM_SCENE_DIRECTORY}/scene_phantom_${PHANTOM_SHAPE}.xml")
  list(APPEND PLANNING_SCENE_FILES
    "${PLANNING_SCENE_DIRECTORY}/phantom_${PHANTOM_SHAPE}.stl"
    "${PLANNING_SCENE_DIRECTORY}/planning_scene_${PHANTOM_SHAPE}.yaml")
endforeach()

# DEPENDS lists every input, so a change to the script, the YAML files or the probe model
# regenerates the scenes and meshes.
add_custom_command(
  OUTPUT ${PHANTOM_SCENE_FILES} ${PLANNING_SCENE_FILES}
  COMMAND "${Python3_EXECUTABLE}" "${PHANTOM_GENERATOR_SCRIPT}"
    --config "${SYNTHETIC_SURFACE_YAML}"
    --scene "${PROBE_MUJOCO_DIRECTORY}/scene_probe.xml"
    --panda-model "${PROBE_MUJOCO_DIRECTORY}/panda_probe.xml"
    --output-dir "${PHANTOM_SCENE_DIRECTORY}"
    --planning-scene "${PLANNING_SCENE_TEMPLATE_YAML}"
    --planning-scene-output-dir "${PLANNING_SCENE_DIRECTORY}"
  DEPENDS
    "${PHANTOM_GENERATOR_SCRIPT}"
    "${SYNTHETIC_SURFACE_YAML}"
    "${PLANNING_SCENE_TEMPLATE_YAML}"
    "${PROBE_MUJOCO_DIRECTORY}/scene_probe.xml"
    "${PROBE_MUJOCO_DIRECTORY}/panda_probe.xml"
  COMMENT "Generating the MuJoCo scenes, MoveIt meshes and planning scenes of the phantom"
  VERBATIM
)
add_custom_target(phantom_scenes ALL DEPENDS ${PHANTOM_SCENE_FILES} ${PLANNING_SCENE_FILES})
install(
  DIRECTORY "${PHANTOM_SCENE_DIRECTORY}" "${PLANNING_SCENE_DIRECTORY}"
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_probe_sim_launch test/test_probe_sim_launch.py)
  ament_add_pytest_test(test_probe_moveit_config test/test_probe_moveit_config.py)
  ament_add_pytest_test(test_probe_sim_moveit_launch test/test_probe_sim_moveit_launch.py)
  ament_add_pytest_test(test_scan_path_files test/test_scan_path_files.py)
  ament_add_pytest_test(test_phantom_scenes test/test_phantom_scenes.py)
endif()

ament_package()
