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
Tests of forward_kinematics.

The first tests use small hand-written URDFs with answers that can be worked out on paper.
The last tests expand the real probe URDF with xacro and check the Panda's textbook values.
"""

import math
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
import numpy
import pytest
import yaml

from ultrasound_scan_analysis.forward_kinematics import (
    axis_angle_to_matrix, chain_from_urdf, rpy_to_matrix)

# Two revolute joints about z, links of 1.0 m and 0.5 m along x, and a fixed tip joint that
# turns the tip frame by 90 degrees about z.
PLANAR_URDF = """<?xml version="1.0"?>
<robot name="planar">
  <link name="base"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="tip"/>
  <joint name="joint1" type="revolute">
    <parent link="base"/>
    <child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="1.0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="tip_joint" type="fixed">
    <parent link="link2"/>
    <child link="tip"/>
    <origin xyz="0.5 0 0" rpy="0 0 1.5707963"/>
  </joint>
</robot>
"""


def elementary_rotation_x(angle):
    """Return the rotation matrix about x, written out."""
    return numpy.array([[1, 0, 0],
                        [0, math.cos(angle), -math.sin(angle)],
                        [0, math.sin(angle), math.cos(angle)]])


def elementary_rotation_y(angle):
    """Return the rotation matrix about y, written out."""
    return numpy.array([[math.cos(angle), 0, math.sin(angle)],
                        [0, 1, 0],
                        [-math.sin(angle), 0, math.cos(angle)]])


def elementary_rotation_z(angle):
    """Return the rotation matrix about z, written out."""
    return numpy.array([[math.cos(angle), -math.sin(angle), 0],
                        [math.sin(angle), math.cos(angle), 0],
                        [0, 0, 1]])


def test_rpy_single_angles_equal_elementary_rotations():
    """Only roll, only pitch or only yaw gives the matching elementary rotation."""
    assert numpy.allclose(rpy_to_matrix(0.4, 0, 0), elementary_rotation_x(0.4), atol=1e-12)
    assert numpy.allclose(rpy_to_matrix(0, 0.4, 0), elementary_rotation_y(0.4), atol=1e-12)
    assert numpy.allclose(rpy_to_matrix(0, 0, 0.4), elementary_rotation_z(0.4), atol=1e-12)


def test_rpy_combined_is_rz_ry_rx():
    """The URDF convention is R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    expected = (elementary_rotation_z(0.3) @ elementary_rotation_y(0.2)
                @ elementary_rotation_x(0.1))
    assert numpy.allclose(rpy_to_matrix(0.1, 0.2, 0.3), expected, atol=1e-12)


def test_axis_angle_non_unit_axis_rotates_x_to_y():
    """A quarter turn about z (axis of length 2) maps x to y."""
    rotated = axis_angle_to_matrix((0, 0, 2), math.pi / 2) @ numpy.array([1.0, 0.0, 0.0])
    assert numpy.allclose(rotated, [0.0, 1.0, 0.0], atol=1e-12)


def test_planar_chain_joint_names_in_order():
    """joint_names lists the two movable joints, not the fixed one."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    assert chain.joint_names == ['joint1', 'joint2']


def test_planar_chain_tip_positions():
    """Both elbow configurations give the positions worked out on paper."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    straight_up = chain.tip_transform({'joint1': math.pi / 2, 'joint2': 0.0})
    assert numpy.allclose(straight_up[:3, 3], [0.0, 1.5, 0.0], atol=1e-9)
    elbow_bent = chain.tip_transform({'joint1': math.pi / 2, 'joint2': -math.pi / 2})
    assert numpy.allclose(elbow_bent[:3, 3], [0.5, 1.0, 0.0], atol=1e-9)


def test_planar_chain_tip_rotation_includes_fixed_joint_yaw():
    """At q = (pi/2, 0) the tip is turned by pi/2 (joint 1) plus 1.5707963 (fixed joint)."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    tip = chain.tip_transform({'joint1': math.pi / 2, 'joint2': 0.0})
    assert numpy.allclose(tip[:3, :3], elementary_rotation_z(math.pi / 2 + 1.5707963), atol=1e-9)


def test_extra_joint_positions_are_ignored():
    """A key that is not a chain joint does no harm."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    tip = chain.tip_transform({'joint1': 0.0, 'joint2': 0.0, 'finger_joint': 5.0})
    assert numpy.allclose(tip[:3, 3], [1.5, 0.0, 0.0], atol=1e-9)


def test_joint_without_axis_rotates_about_x():
    """The URDF spec says the default axis is (1, 0, 0)."""
    urdf = """<robot name="r">
      <link name="base"/><link name="tip"/>
      <joint name="no_axis_joint" type="revolute">
        <parent link="base"/><child link="tip"/>
        <origin xyz="0 0 0.3"/>
      </joint>
    </robot>"""
    chain = chain_from_urdf(urdf, 'base', 'tip')
    tip = chain.tip_transform({'no_axis_joint': 0.7})
    assert numpy.allclose(tip[:3, :3], elementary_rotation_x(0.7), atol=1e-12)
    assert numpy.allclose(tip[:3, 3], [0.0, 0.0, 0.3], atol=1e-12)


def test_unparsable_xml_raises():
    """Text that is not XML raises ValueError."""
    with pytest.raises(ValueError, match='XML'):
        chain_from_urdf('this is <not xml', 'base', 'tip')


def test_unknown_links_raise_and_name_the_link():
    """A missing tip link or base link is named in the message."""
    with pytest.raises(ValueError, match='no_such_tip'):
        chain_from_urdf(PLANAR_URDF, 'base', 'no_such_tip')
    with pytest.raises(ValueError, match='no_such_base'):
        chain_from_urdf(PLANAR_URDF, 'no_such_base', 'tip')


def test_base_that_is_not_an_ancestor_raises():
    """link2 is below link1, so link2 is not an ancestor of link1."""
    with pytest.raises(ValueError, match='link2'):
        chain_from_urdf(PLANAR_URDF, 'link2', 'link1')


@pytest.mark.parametrize('joint_type', ['prismatic', 'floating', 'planar'])
def test_unsupported_joint_type_raises_and_names_the_joint(joint_type):
    """Prismatic, floating and planar joints are refused, naming the joint."""
    urdf = f"""<robot name="r">
      <link name="base"/><link name="tip"/>
      <joint name="sliding_joint" type="{joint_type}">
        <parent link="base"/><child link="tip"/>
      </joint>
    </robot>"""
    with pytest.raises(ValueError, match='sliding_joint'):
        chain_from_urdf(urdf, 'base', 'tip')


def test_missing_joint_position_raises_and_names_the_joint():
    """A movable chain joint without a value is named in the error."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    with pytest.raises(ValueError, match='joint2'):
        chain.tip_transform({'joint1': 0.0})


# ----- Real probe URDF -----

PROBE_PACKAGE = 'ultrasound_probe_description'


@pytest.fixture(scope='module')
def probe_urdf_text():
    """Expand panda_probe_sim.urdf.xacro of the installed probe description with xacro."""
    share_dir = get_package_share_directory(PROBE_PACKAGE)
    xacro_file = os.path.join(share_dir, 'urdf', 'panda_probe_sim.urdf.xacro')
    return subprocess.run(['xacro', xacro_file], check=True, capture_output=True,
                          text=True).stdout


@pytest.fixture(scope='module')
def tip_offset_along_flange_m():
    """Return the distance flange to probe tip: mount thickness plus probe height (from YAML)."""
    share_dir = get_package_share_directory(PROBE_PACKAGE)
    with open(os.path.join(share_dir, 'config', 'probe_geometry.yaml'),
              encoding='utf-8') as geometry_file:
        geometry = yaml.safe_load(geometry_file)
    return geometry['mount']['thickness_z_m'] + geometry['probe']['size_z_m']


ARM_JOINT_NAMES = [f'panda_joint{number}' for number in range(1, 8)]
ZERO_POSITIONS = {name: 0.0 for name in ARM_JOINT_NAMES}
READY_POSITIONS = dict(zip(
    ARM_JOINT_NAMES,
    [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4]))


def test_real_urdf_flange_at_zero_matches_panda_textbook(probe_urdf_text):
    """At q = 0 panda_link8 is at (0.088, 0, 0.926) m and its z axis points down."""
    chain = chain_from_urdf(probe_urdf_text, 'panda_link0', 'panda_link8')
    flange = chain.tip_transform(ZERO_POSITIONS)
    assert numpy.allclose(flange[:3, 3], [0.088, 0.0, 0.926], atol=1e-6)
    assert numpy.allclose(flange[:3, 2], [0.0, 0.0, -1.0], atol=1e-9)


def test_real_urdf_probe_tip_at_zero(probe_urdf_text, tip_offset_along_flange_m):
    """At q = 0 the probe tip is below the flange by mount thickness plus probe height."""
    chain = chain_from_urdf(probe_urdf_text, 'panda_link0', 'probe_tip')
    tip = chain.tip_transform(ZERO_POSITIONS)
    assert numpy.allclose(tip[:3, 3], [0.088, 0.0, 0.926 - tip_offset_along_flange_m], atol=1e-6)


def test_real_urdf_probe_tip_at_ready_pose(probe_urdf_text):
    """Regression value at the ready pose (computed with the same method during briefing)."""
    chain = chain_from_urdf(probe_urdf_text, 'panda_link0', 'probe_tip')
    tip = chain.tip_transform(READY_POSITIONS)
    assert numpy.allclose(tip[:3, 3], [0.30689, 0.0, 0.45928], atol=1e-4)


def test_real_urdf_joint_names(probe_urdf_text):
    """The chain to the probe tip has exactly the seven arm joints, in order."""
    chain = chain_from_urdf(probe_urdf_text, 'panda_link0', 'probe_tip')
    assert chain.joint_names == ARM_JOINT_NAMES
