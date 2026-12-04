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

# Build file of ultrasound_probe_description. Installs the geometry YAML, the xacro files and
# the generated STL meshes, generates and installs the MuJoCo model, and registers the pytest
# files that check them.
cmake_minimum_required(VERSION 3.8)
project(ultrasound_probe_description)

find_package(ament_cmake REQUIRED)
find_package(franka_description REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

install(
  DIRECTORY config urdf meshes
  DESTINATION share/${PROJECT_NAME}
)

# The MuJoCo model is generated at build time and not committed. MuJoCo resolves meshdir relative
# to the model file, and the Panda meshes live in the franka_description package, so the model
# needs the absolute path of Franka's assets folder, which only exists on the machine that builds.
# franka_description_DIR is .../share/franka_description/cmake, so the folder with Franka's
# MuJoCo files is ../mujoco/franka from there.
set(FRANKA_MUJOCO_DIRECTORY "${franka_description_DIR}/../mujoco/franka")
set(MUJOCO_MODEL_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/mujoco")
set(GENERATOR_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_mujoco_model.py")
set(MESH_GENERATOR_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_placeholder_meshes.py")
set(GEOMETRY_YAML "${CMAKE_CURRENT_SOURCE_DIR}/config/probe_geometry.yaml")
# Franka's MuJoCo model carries FR3 joint limits, but the robot is a Panda and MoveIt plans with
# the URDF limits. The generator reads the Panda limits from Franka's sim xacro. Our own top-level
# xacro cannot be used here: its $(find ultrasound_probe_description) does not resolve before
# the package is installed.
set(ARM_XACRO "${franka_description_DIR}/../robots/sim/panda_arm_sim.urdf.xacro")
set(ARM_MACRO_XACRO "${franka_description_DIR}/../robots/common/panda_arm.xacro")

# DEPENDS lists every input, so a change to a script, the YAML or Franka's files regenerates the model.
add_custom_command(
  OUTPUT "${MUJOCO_MODEL_DIRECTORY}/panda_probe.xml" "${MUJOCO_MODEL_DIRECTORY}/scene_probe.xml"
  COMMAND "${Python3_EXECUTABLE}" "${GENERATOR_SCRIPT}"
    --panda-model "${FRANKA_MUJOCO_DIRECTORY}/panda_ng.xml"
    --scene "${FRANKA_MUJOCO_DIRECTORY}/scene_ng.xml"
    --config "${GEOMETRY_YAML}"
    --arm-xacro "${ARM_XACRO}"
    --output-dir "${MUJOCO_MODEL_DIRECTORY}"
  DEPENDS
    "${GENERATOR_SCRIPT}"
    "${MESH_GENERATOR_SCRIPT}"
    "${GEOMETRY_YAML}"
    "${FRANKA_MUJOCO_DIRECTORY}/panda_ng.xml"
    "${FRANKA_MUJOCO_DIRECTORY}/scene_ng.xml"
    "${ARM_XACRO}"
    "${ARM_MACRO_XACRO}"
  COMMENT "Generating the MuJoCo model with the probe"
  VERBATIM
)
add_custom_target(mujoco_model ALL
  DEPENDS "${MUJOCO_MODEL_DIRECTORY}/panda_probe.xml" "${MUJOCO_MODEL_DIRECTORY}/scene_probe.xml"
)
install(
  DIRECTORY "${MUJOCO_MODEL_DIRECTORY}"
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_probe_description test/test_probe_description.py)
  ament_add_pytest_test(test_mujoco_model test/test_mujoco_model.py)
endif()

ament_package()
