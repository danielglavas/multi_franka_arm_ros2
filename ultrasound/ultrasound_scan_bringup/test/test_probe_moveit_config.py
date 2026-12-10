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
Tests of the MoveIt configuration files of the probe robot (P2-T2).

The installed xacro and YAML files are processed and compared with each other and with the URDF
and with Franka's own files. Nothing is started.
"""

import itertools
from pathlib import Path
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

BRINGUP_SHARE = Path(get_package_share_directory('ultrasound_scan_bringup'))
PROBE_DESCRIPTION_SHARE = Path(get_package_share_directory('ultrasound_probe_description'))
FRANKA_MOVEIT_SHARE = Path(get_package_share_directory('franka_moveit_config'))
FRANKA_BRINGUP_SHARE = Path(get_package_share_directory('franka_bringup'))

SRDF_XACRO = BRINGUP_SHARE / 'srdf' / 'panda_probe.srdf.xacro'
URDF_XACRO = PROBE_DESCRIPTION_SHARE / 'urdf' / 'panda_probe_sim.urdf.xacro'
FRANKA_SRDF_XACRO = FRANKA_MOVEIT_SHARE / 'srdf' / 'panda_arm.srdf.xacro'
KINEMATICS_YAML = BRINGUP_SHARE / 'config' / 'probe_kinematics.yaml'
JOINT_LIMITS_YAML = BRINGUP_SHARE / 'config' / 'probe_joint_limits.yaml'
MOVEIT_CONTROLLERS_YAML = BRINGUP_SHARE / 'config' / 'probe_moveit_controllers.yaml'
SIM_CONTROLLERS_YAML = BRINGUP_SHARE / 'config' / 'probe_moveit_sim_controllers.yaml'
FRANKA_SIM_CONTROLLERS_YAML = \
    FRANKA_BRINGUP_SHARE / 'config' / 'sim' / 'single_sim_controllers.yaml'

PROBE_LINKS = ('probe_mount', 'probe_tip', 'camera_link')
FIXED_CHAIN_LINKS = ('panda_link7', 'panda_link8') + PROBE_LINKS
ARM_LINKS_0_TO_6 = tuple(f'panda_link{index}' for index in range(7))


def process_xacro_to_root(xacro_path, mappings=None):
    """Process a xacro file and return the root element of the resulting XML."""
    return ElementTree.fromstring(xacro.process_file(str(xacro_path), mappings=mappings).toxml())


def read_disabled_pairs(srdf_root) -> dict:
    """Return the disabled collision pairs of an SRDF as {frozenset of two link names: reason}."""
    return {
        frozenset((entry.get('link1'), entry.get('link2'))): entry.get('reason')
        for entry in srdf_root.iter('disable_collisions')
    }


def count_disabled_entries(srdf_root) -> int:
    """Return how many disable_collisions entries the SRDF has (duplicates counted)."""
    return len(list(srdf_root.iter('disable_collisions')))


def pairs_joining_probe_and_arm(disabled_pairs) -> list:
    """Return the disabled pairs that join a probe link with one of panda_link0 to panda_link6."""
    return [
        pair for pair in disabled_pairs
        if any(link in PROBE_LINKS for link in pair)
        and any(link in ARM_LINKS_0_TO_6 for link in pair)
    ]


def read_yaml(path):
    """Load a YAML file and return its contents."""
    with open(path, encoding='utf-8') as yaml_file:
        return yaml.safe_load(yaml_file)


@pytest.fixture(scope='module')
def srdf_root():
    """Return the processed SRDF of the probe robot."""
    return process_xacro_to_root(SRDF_XACRO)


@pytest.fixture(scope='module')
def urdf_root():
    """Return the processed URDF of the probe robot with default arguments."""
    return process_xacro_to_root(URDF_XACRO)


def test_srdf_has_one_group_with_one_chain(srdf_root):
    """The SRDF has exactly one group, panda_probe, holding one chain panda_link0 to probe_tip."""
    groups = srdf_root.findall('group')
    assert [group.get('name') for group in groups] == ['panda_probe']
    children = list(groups[0])
    assert len(children) == 1 and children[0].tag == 'chain'
    assert children[0].get('base_link') == 'panda_link0'
    assert children[0].get('tip_link') == 'probe_tip'


def test_srdf_names_exist_in_urdf(srdf_root, urdf_root):
    """Every link and joint named anywhere in the SRDF exists in the URDF."""
    urdf_links = {link.get('name') for link in urdf_root.iter('link')}
    # findall('joint') only returns direct children, so the joints inside ros2_control are skipped.
    urdf_joints = {joint.get('name') for joint in urdf_root.findall('joint')}
    named_links = set()
    named_joints = set()
    for chain in srdf_root.iter('chain'):
        named_links.update((chain.get('base_link'), chain.get('tip_link')))
    for entry in srdf_root.iter('disable_collisions'):
        named_links.update((entry.get('link1'), entry.get('link2')))
    for virtual_joint in srdf_root.iter('virtual_joint'):
        named_links.add(virtual_joint.get('child_link'))
    for group_state in srdf_root.iter('group_state'):
        named_joints.update(joint.get('name') for joint in group_state.iter('joint'))
    assert named_links, 'no link names found in the SRDF'
    assert named_joints, 'no joint names found in the SRDF'
    assert named_links <= urdf_links, f'links not in the URDF: {sorted(named_links - urdf_links)}'
    assert named_joints <= urdf_joints, \
        f'joints not in the URDF: {sorted(named_joints - urdf_joints)}'


def test_arm_pairs_equal_franka_pairs(srdf_root):
    """The pairs between two panda_link* links equal Franka's pairs, reasons included."""
    our_arm_pairs = {
        pair: reason for pair, reason in read_disabled_pairs(srdf_root).items()
        if all(link.startswith('panda_link') for link in pair)
    }
    franka_root = process_xacro_to_root(FRANKA_SRDF_XACRO, mappings={'hand': 'false'})
    franka_pairs = read_disabled_pairs(franka_root)
    assert len(franka_pairs) == 22, 'Franka changed its arm pairs, check this test and the SRDF'
    assert our_arm_pairs == franka_pairs


def test_all_pairs_among_fixed_chain_links_disabled(srdf_root):
    """All 10 pairs among link7, link8, mount, tip and camera are disabled, with the reasons."""
    expected_reasons = {
        frozenset(('panda_link7', 'panda_link8')): 'Adjacent',
        frozenset(('panda_link8', 'probe_mount')): 'Adjacent',
        frozenset(('probe_mount', 'probe_tip')): 'Adjacent',
        frozenset(('probe_mount', 'camera_link')): 'Adjacent',
        frozenset(('panda_link7', 'probe_mount')): 'Never',
        frozenset(('panda_link7', 'probe_tip')): 'Never',
        frozenset(('panda_link7', 'camera_link')): 'Never',
        frozenset(('panda_link8', 'probe_tip')): 'Never',
        frozenset(('panda_link8', 'camera_link')): 'Never',
        frozenset(('probe_tip', 'camera_link')): 'Never',
    }
    all_pairs = {frozenset(pair) for pair in itertools.combinations(FIXED_CHAIN_LINKS, 2)}
    assert set(expected_reasons) == all_pairs, 'the test table itself is incomplete'
    disabled = read_disabled_pairs(srdf_root)
    for pair, reason in expected_reasons.items():
        assert pair in disabled, f'pair {sorted(pair)} is not disabled'
        assert disabled[pair] == reason, f'pair {sorted(pair)} has reason {disabled[pair]}'


def test_no_pair_between_probe_and_arm_links_0_to_6(srdf_root):
    """No disabled pair joins a probe link with panda_link0 to panda_link6; 31 entries in total."""
    disabled = read_disabled_pairs(srdf_root)
    assert pairs_joining_probe_and_arm(disabled) == []
    assert count_disabled_entries(srdf_root) == 31, 'duplicate or missing disabled pairs'
    assert len(disabled) == 31


def test_pair_check_detects_a_forbidden_pair(srdf_root):
    """The check of the test above fails if panda_link6 and camera_link were disabled."""
    disabled = read_disabled_pairs(srdf_root)
    disabled[frozenset(('panda_link6', 'camera_link'))] = 'Never'
    assert pairs_joining_probe_and_arm(disabled) == [frozenset(('panda_link6', 'camera_link'))]


def test_ready_state_within_limits_and_equals_initial_positions(srdf_root, urdf_root):
    """The ready group state is inside the URDF joint limits and equals the initial positions."""
    ready_states = [state for state in srdf_root.iter('group_state')
                    if state.get('name') == 'ready']
    assert len(ready_states) == 1
    ready_values = {joint.get('name'): float(joint.get('value'))
                    for joint in ready_states[0].iter('joint')}
    assert len(ready_values) == 7

    limits = {joint.get('name'): (float(joint.find('limit').get('lower')),
                                  float(joint.find('limit').get('upper')))
              for joint in urdf_root.findall('joint') if joint.find('limit') is not None
              and joint.get('type') == 'revolute'}
    initial_positions = {}
    for joint in urdf_root.find('ros2_control').iter('joint'):
        for parameter in joint.findall('param'):
            if parameter.get('name') == 'initial_position':
                initial_positions[joint.get('name')] = float(parameter.text)

    for name, value in ready_values.items():
        lower, upper = limits[name]
        assert lower <= value <= upper, f'{name}: {value} outside [{lower}, {upper}]'
        assert abs(value - initial_positions[name]) < 1e-9, \
            f'{name}: ready {value} differs from initial_position {initial_positions[name]}'


def test_kinematics_yaml_has_solver():
    """probe_kinematics.yaml has the key panda_probe with a kinematics_solver."""
    kinematics = read_yaml(KINEMATICS_YAML)
    assert 'panda_probe' in kinematics
    assert kinematics['panda_probe'].get('kinematics_solver')


def test_joint_limits_yaml_joints_match_urdf(urdf_root):
    """probe_joint_limits.yaml has the top-level key joint_limits with the URDF's 7 arm joints."""
    config = read_yaml(JOINT_LIMITS_YAML)
    assert 'joint_limits' in config
    urdf_arm_joints = [joint.get('name') for joint in urdf_root.findall('joint')
                       if joint.get('type') == 'revolute']
    assert len(urdf_arm_joints) == 7
    assert sorted(config['joint_limits']) == sorted(urdf_arm_joints)


def test_joint_limits_yaml_keys_and_values():
    """Each joint has only the two acceleration keys; the values are 25 % of libfranka's."""
    joint_limits = read_yaml(JOINT_LIMITS_YAML)['joint_limits']
    # libfranka 0.9.2, franka/rate_limiting.h, kMaxJointAcceleration (rad/s^2), joints 1 to 7.
    libfranka_max_acceleration = (15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0)
    for index, libfranka_value in enumerate(libfranka_max_acceleration, start=1):
        limits = joint_limits[f'panda_joint{index}']
        # Exact key set: a velocity, position or jerk key added later must fail this test.
        assert set(limits) == {'has_acceleration_limits', 'max_acceleration'}
        assert limits['has_acceleration_limits'] is True
        assert abs(limits['max_acceleration'] - 0.25 * libfranka_value) < 1e-12


def test_arm_controller_joints_match_urdf(urdf_root):
    """panda_arm_controller has the same joint list in both YAML files, equal to the URDF's arm."""
    moveit_joints = read_yaml(MOVEIT_CONTROLLERS_YAML)['panda_arm_controller']['joints']
    sim_config = read_yaml(SIM_CONTROLLERS_YAML)
    sim_joints = sim_config['panda_arm_controller']['ros__parameters']['joints']
    urdf_arm_joints = [joint.get('name') for joint in urdf_root.findall('joint')
                       if joint.get('type') == 'revolute']
    assert len(urdf_arm_joints) == 7
    assert moveit_joints == sim_joints
    assert moveit_joints == urdf_arm_joints


def test_sim_controllers_yaml_content():
    """The sim controller YAML defines both controllers and copies Franka's mujoco_server."""
    config = read_yaml(SIM_CONTROLLERS_YAML)
    defined = config['controller_manager']['ros__parameters']
    assert defined['multi_mode_controller']['type'] == 'multi_mode_controller/MultiModeController'
    assert defined['panda_arm_controller']['type'] == \
        'joint_trajectory_controller/JointTrajectoryController'
    franka_config = read_yaml(FRANKA_SIM_CONTROLLERS_YAML)
    assert config['mujoco_server'] == franka_config['mujoco_server']
