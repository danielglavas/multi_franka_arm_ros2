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

# Build file of ultrasound_scan_bringup: installs the launch files and runs the launch file tests.
cmake_minimum_required(VERSION 3.8)
project(ultrasound_scan_bringup)

find_package(ament_cmake REQUIRED)

# Launch files, YAML configuration, SRDF xacro and RViz configuration end up in
# share/ultrasound_scan_bringup/<folder>.
install(DIRECTORY launch config srdf rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_probe_sim_launch test/test_probe_sim_launch.py)
  ament_add_pytest_test(test_probe_moveit_config test/test_probe_moveit_config.py)
  ament_add_pytest_test(test_probe_sim_moveit_launch test/test_probe_sim_moveit_launch.py)
  ament_add_pytest_test(test_scan_path_files test/test_scan_path_files.py)
endif()

ament_package()
