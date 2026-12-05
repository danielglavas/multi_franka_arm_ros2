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
Tests of probe_sim.launch.py (P1-T4).

The installed launch file is loaded from the share directory. Nothing is started: the tests only
check the launch description, the files it points to, and the contents of those files.
"""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
import pytest
import xacro
import yaml

LAUNCH_FILE = Path(get_package_share_directory('ultrasound_scan_bringup')) / 'launch' / \
    'probe_sim.launch.py'


def load_launch_module():
    """Import the installed probe_sim.launch.py as a module and return it."""
    spec = importlib.util.spec_from_file_location('probe_sim_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def launch_module():
    """Return the loaded launch module, shared by all tests."""
    return load_launch_module()


def test_file_paths_exist(launch_module):
    """Each of the five files the launch file uses exists."""
    paths = launch_module.probe_sim_file_paths()
    assert set(paths) == {'robot_xacro', 'mujoco_scene', 'mujoco_server_launch',
                          'controller_config', 'rviz_config'}
    for key, path in paths.items():
        assert Path(path).is_file(), f'{key}: {path} is not a file'


def test_launch_description_contents(launch_module):
    """The launch description holds the expected arguments, include and nodes."""
    description = launch_module.generate_launch_description()
    assert isinstance(description, LaunchDescription)
    entities = description.entities

    includes = [e for e in entities if isinstance(e, IncludeLaunchDescription)]
    assert len(includes) == 1

    arguments = {e.name: e for e in entities if isinstance(e, DeclareLaunchArgument)}
    assert set(arguments) == {'use_rviz', 'unpause'}
    for argument in arguments.values():
        assert argument.default_value[0].perform(None) == 'false'

    nodes = [e for e in entities if isinstance(e, Node)]
    state_publishers = [n for n in nodes if n.node_package == 'robot_state_publisher'
                        and n.node_executable == 'robot_state_publisher']
    assert len(state_publishers) == 1
    rviz_nodes = [n for n in nodes if n.node_package == 'rviz2'
                  and n.node_executable == 'rviz2']
    assert len(rviz_nodes) == 1
    assert rviz_nodes[0].condition is not None
    spawners = [n for n in nodes if n.node_package == 'controller_manager'
                and n.node_executable == 'spawner']
    assert len(spawners) == len(launch_module.SPAWNED_CONTROLLERS)


def test_spawned_controllers_defined_in_yaml(launch_module):
    """Every spawned controller is defined with a type in the controller config YAML."""
    config_path = launch_module.probe_sim_file_paths()['controller_config']
    with open(config_path, encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    defined = config['controller_manager']['ros__parameters']
    for name in launch_module.SPAWNED_CONTROLLERS:
        assert name in defined, f'{name} missing in controller config'
        assert 'type' in defined[name], f'{name} has no type'


def test_robot_xacro_has_probe_and_no_gripper(launch_module):
    """The robot xacro with default arguments has the probe links, ros2_control, no gripper."""
    xacro_path = launch_module.probe_sim_file_paths()['robot_xacro']
    urdf_text = xacro.process_file(xacro_path).toxml()
    root = ElementTree.fromstring(urdf_text)
    link_names = [link.get('name') for link in root.iter('link')]
    for required in ('probe_mount', 'probe_tip', 'camera_link'):
        assert required in link_names
    assert root.find('ros2_control') is not None
    for name in link_names:
        assert 'hand' not in name and 'finger' not in name, f'unexpected link {name}'


def test_mujoco_scene_has_probe_tip_and_ee_site(launch_module):
    """scene_probe.xml (with its include) has the probe_tip body and the panda_ee_site site."""
    scene_path = Path(launch_module.probe_sim_file_paths()['mujoco_scene'])
    scene_root = ElementTree.parse(scene_path).getroot()
    roots = [scene_root]
    for include in scene_root.iter('include'):
        roots.append(ElementTree.parse(scene_path.parent / include.get('file')).getroot())
    body_names = [b.get('name') for r in roots for b in r.iter('body')]
    site_names = [s.get('name') for r in roots for s in r.iter('site')]
    assert 'probe_tip' in body_names
    assert 'panda_ee_site' in site_names
