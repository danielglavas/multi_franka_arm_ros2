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
Tests of the scan path executor's YAML files in config/ (P2-T4).

The two test pose lists (reachable and unreachable) and the parameter file of the node are read
from the installed share directory. Nothing is started.
"""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

CONFIG_DIRECTORY = Path(get_package_share_directory('ultrasound_scan_bringup')) / 'config'

# Panda reach in metres, and the top of the phantom (planning_scene.yaml: z of the box centre
# 0.0625 m + half the height 0.0625 m).
PANDA_REACH_M = 0.855
PHANTOM_TOP_Z_M = 0.125

# Defaults of the node's parameters, as written in the table of the P2-T4 brief and declared in
# src/scan_path_executor.cpp. These literals and the node must change together.
NODE_DEFAULT_PARAMETERS = {
    'planning_group': 'panda_probe',
    'pose_frame': 'panda_link0',
    'minimum_path_fraction': 1.0,
    'cartesian_step_m': 0.005,
    'jump_threshold': 5.0,
    'max_velocity_scaling': 0.1,
    'max_acceleration_scaling': 0.1,
    'velocity_guard_margin': 0.05,
    'planning_time_s': 5.0,
    'current_state_timeout_s': 5.0,
    'ready_state_name': 'ready',
    'ready_tolerance_rad': 0.01,
    'ik_timeout_s': 0.5,
}


def load_yaml(file_name: str) -> dict:
    """Read a YAML file of the config directory and return its contents."""
    with open(CONFIG_DIRECTORY / file_name, encoding='utf-8') as yaml_file:
        return yaml.safe_load(yaml_file)


def distance_from_origin(pose: dict) -> float:
    """Return the distance in metres of a pose's position from the frame origin."""
    position = pose['position']
    return math.sqrt(position['x'] ** 2 + position['y'] ** 2 + position['z'] ** 2)


@pytest.fixture(scope='module')
def reachable():
    """Return the parsed reachable pose list."""
    return load_yaml('test_scan_path_reachable.yaml')


@pytest.fixture(scope='module')
def unreachable():
    """Return the parsed unreachable pose list."""
    return load_yaml('test_scan_path_unreachable.yaml')


@pytest.mark.parametrize('file_name', [
    'test_scan_path_reachable.yaml', 'test_scan_path_unreachable.yaml'])
def test_pose_file_frame_count_and_quaternions(file_name):
    """Both pose files: frame panda_link0, 5 poses, every quaternion has unit length."""
    pose_array = load_yaml(file_name)
    assert pose_array['header']['frame_id'] == 'panda_link0'
    assert len(pose_array['poses']) == 5
    for index, pose in enumerate(pose_array['poses']):
        orientation = pose['orientation']
        norm = math.sqrt(sum(orientation[axis] ** 2 for axis in 'xyzw'))
        assert abs(norm - 1.0) < 1e-6, f'pose {index}: quaternion norm {norm}'


def test_reachable_file_is_inside_reach_and_above_phantom(reachable):
    """Reachable file: all poses within the Panda reach and above the phantom top."""
    for index, pose in enumerate(reachable['poses']):
        assert distance_from_origin(pose) < PANDA_REACH_M, f'pose {index} is out of reach'
        assert pose['position']['z'] > PHANTOM_TOP_Z_M, f'pose {index} is below the phantom top'


def test_unreachable_file_differs_only_in_pose_two(reachable, unreachable):
    """Unreachable file: equal to the reachable one except pose 2, which is out of reach."""
    for index in (0, 1, 3, 4):
        assert unreachable['poses'][index] == reachable['poses'][index], f'pose {index} differs'
    assert unreachable['poses'][2] != reachable['poses'][2]
    assert distance_from_origin(unreachable['poses'][2]) > PANDA_REACH_M


def test_parameter_file_equals_node_defaults():
    """scan_path_executor.yaml holds exactly the node's default parameter values."""
    parameter_file = load_yaml('scan_path_executor.yaml')
    assert parameter_file['scan_path_executor']['ros__parameters'] == NODE_DEFAULT_PARAMETERS
