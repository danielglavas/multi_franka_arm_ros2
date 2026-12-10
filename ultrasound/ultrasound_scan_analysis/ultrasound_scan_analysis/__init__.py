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

"""
Offline analysis of a scan run: how well did the robot follow what was commanded.

Modules:
    forward_kinematics: URDF chain to a transform, in numpy (no ROS imports).
    tracking_error: error and deviation maths on arrays (no ROS imports).
    bag_reading: the only module that reads rosbags.
    record_tracking_run: command-line tool that records the topics needed.
    tracking_error_report: command-line tool that prints the report.
"""
