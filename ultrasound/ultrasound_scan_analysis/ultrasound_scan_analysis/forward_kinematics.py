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
Forward kinematics of a URDF chain, written out by hand in numpy (no ROS imports).

Why this exists: the report needs the pose of the probe tip for every recorded joint
configuration, and `kdl_parser_py` is not installed. A URDF is a tree of links connected by
joints. Between a base link and a tip link there is one chain of joints, and every joint gives
one 4x4 transform:

    T_joint = T_origin * R_axis(q)

T_origin is the fixed placement of the joint frame in its parent link frame (the
`<origin xyz rpy>` tag). R_axis(q) is the rotation about the joint axis by the joint position q
(only revolute and continuous joints; a fixed joint has no such part). The pose of the tip in the
base frame is the product of all joint transforms from the base to the tip:

    T_base_tip = T_joint_1 * T_joint_2 * ... * T_joint_n

All positions are in metres, all angles in radians.
"""

from dataclasses import dataclass
from typing import List, Mapping
import xml.etree.ElementTree as ElementTree

import numpy


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> numpy.ndarray:
    """
    Return the 3x3 rotation matrix of a URDF `rpy` triple (radians).

    URDF convention (fixed axes): first roll about x, then pitch about y, then yaw about z, all
    about the fixed parent axes, which gives R = Rz(yaw) * Ry(pitch) * Rx(roll).
    """
    cos_roll, sin_roll = numpy.cos(roll), numpy.sin(roll)
    cos_pitch, sin_pitch = numpy.cos(pitch), numpy.sin(pitch)
    cos_yaw, sin_yaw = numpy.cos(yaw), numpy.sin(yaw)
    rotation_x = numpy.array([[1.0, 0.0, 0.0],
                              [0.0, cos_roll, -sin_roll],
                              [0.0, sin_roll, cos_roll]])
    rotation_y = numpy.array([[cos_pitch, 0.0, sin_pitch],
                              [0.0, 1.0, 0.0],
                              [-sin_pitch, 0.0, cos_pitch]])
    rotation_z = numpy.array([[cos_yaw, -sin_yaw, 0.0],
                              [sin_yaw, cos_yaw, 0.0],
                              [0.0, 0.0, 1.0]])
    return rotation_z @ rotation_y @ rotation_x


def axis_angle_to_matrix(axis, angle_rad: float) -> numpy.ndarray:
    """
    Return the 3x3 rotation matrix for a rotation by angle_rad about axis (Rodrigues' formula).

    The axis need not have unit length; it is normalised here. With the unit axis k and the
    skew-symmetric matrix K of k (K v = k x v):

        R = I + sin(angle) * K + (1 - cos(angle)) * K * K
    """
    axis_vector = numpy.asarray(axis, dtype=float)
    axis_length = numpy.linalg.norm(axis_vector)
    if axis_length == 0.0:
        raise ValueError('rotation axis has length zero')
    unit_x, unit_y, unit_z = axis_vector / axis_length
    skew_symmetric = numpy.array([[0.0, -unit_z, unit_y],
                                  [unit_z, 0.0, -unit_x],
                                  [-unit_y, unit_x, 0.0]])
    return (numpy.eye(3)
            + numpy.sin(angle_rad) * skew_symmetric
            + (1.0 - numpy.cos(angle_rad)) * (skew_symmetric @ skew_symmetric))


def _homogeneous(rotation: numpy.ndarray, translation) -> numpy.ndarray:
    """Return the 4x4 transform with the given 3x3 rotation and translation (x, y, z)."""
    transform = numpy.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


@dataclass
class _ChainJoint:
    """One joint of the chain, with everything needed to compute its transform."""

    name: str
    joint_type: str
    origin_transform: numpy.ndarray  # 4x4, joint frame in parent link frame
    axis: numpy.ndarray  # (3,), only used when the joint is movable

    @property
    def is_movable(self) -> bool:
        """Return True for joints that rotate (revolute and continuous)."""
        return self.joint_type in ('revolute', 'continuous')


class KinematicChain:
    """
    The joints between a base link and a tip link of a URDF, ordered from base to tip.

    Build it with chain_from_urdf(). Then tip_transform() gives the tip pose for any joint
    positions.
    """

    def __init__(self, joints: List[_ChainJoint]):
        """Store the joints (ordered from base to tip) and precompute the movable joint names."""
        self._joints = joints
        self._movable_joint_names = [joint.name for joint in joints if joint.is_movable]

    @property
    def joint_names(self) -> List[str]:
        """Return the names of the movable joints from base to tip, in order."""
        return list(self._movable_joint_names)

    def tip_transform(self, joint_positions: Mapping[str, float]) -> numpy.ndarray:
        """
        Return the 4x4 pose of the tip link in the base link frame (metres).

        joint_positions maps joint name to position in radians. Extra keys are ignored. A
        movable joint of the chain that is missing raises ValueError naming that joint.
        """
        for joint_name in self._movable_joint_names:
            if joint_name not in joint_positions:
                raise ValueError(f'joint_positions has no value for chain joint {joint_name}')
        # T_base_tip = product over the joints of (T_origin * R_axis(q)), base to tip.
        base_to_tip = numpy.eye(4)
        for joint in self._joints:
            base_to_tip = base_to_tip @ joint.origin_transform
            if joint.is_movable:
                joint_rotation = axis_angle_to_matrix(joint.axis, joint_positions[joint.name])
                base_to_tip = base_to_tip @ _homogeneous(joint_rotation, (0.0, 0.0, 0.0))
        return base_to_tip


def _parse_three_numbers(text: str, joint_name: str, tag_name: str) -> List[float]:
    """Parse the "x y z" text of an attribute into three floats, or raise ValueError."""
    try:
        values = [float(value) for value in text.split()]
    except ValueError:
        raise ValueError(f'joint {joint_name}: <{tag_name}> value "{text}" is not three numbers')
    if len(values) != 3:
        raise ValueError(f'joint {joint_name}: <{tag_name}> value "{text}" is not three numbers')
    return values


def _joint_from_element(joint_element: ElementTree.Element) -> _ChainJoint:
    """Build a _ChainJoint from a URDF <joint> element. Missing origin attributes are 0."""
    joint_name = joint_element.get('name', '')
    joint_type = joint_element.get('type', '')
    if joint_type in ('prismatic', 'floating', 'planar'):
        raise ValueError(
            f'joint {joint_name} has type {joint_type}, which is not supported '
            '(only revolute, continuous and fixed joints)')
    if joint_type not in ('revolute', 'continuous', 'fixed'):
        raise ValueError(f'joint {joint_name} has unknown type "{joint_type}"')

    origin_element = joint_element.find('origin')
    translation = [0.0, 0.0, 0.0]
    roll_pitch_yaw = [0.0, 0.0, 0.0]
    if origin_element is not None:
        if origin_element.get('xyz') is not None:
            translation = _parse_three_numbers(origin_element.get('xyz'), joint_name, 'origin xyz')
        if origin_element.get('rpy') is not None:
            roll_pitch_yaw = _parse_three_numbers(
                origin_element.get('rpy'), joint_name, 'origin rpy')
    origin_transform = _homogeneous(rpy_to_matrix(*roll_pitch_yaw), translation)

    # URDF spec: a joint without <axis> rotates about (1, 0, 0).
    axis = [1.0, 0.0, 0.0]
    axis_element = joint_element.find('axis')
    if axis_element is not None and axis_element.get('xyz') is not None:
        axis = _parse_three_numbers(axis_element.get('xyz'), joint_name, 'axis xyz')
    return _ChainJoint(joint_name, joint_type, origin_transform, numpy.array(axis))


def chain_from_urdf(urdf_xml: str, base_link: str, tip_link: str) -> KinematicChain:
    """
    Build the KinematicChain from base_link to tip_link of the URDF text.

    Walks from tip_link up through the parent of each joint until base_link is reached.
    Raises ValueError (naming the cause) for unparsable XML, a link that is not in the URDF,
    a base link that is not an ancestor of the tip link, or a prismatic, floating or planar
    joint in the chain.
    """
    try:
        robot_element = ElementTree.fromstring(urdf_xml)
    except ElementTree.ParseError as error:
        raise ValueError(f'URDF is not valid XML: {error}')

    link_names = {link.get('name') for link in robot_element.findall('link')}
    for link_name in (base_link, tip_link):
        if link_name not in link_names:
            raise ValueError(f'link {link_name} is not in the URDF')

    # Every link except the root is the child of exactly one joint.
    joint_by_child_link = {}
    for joint_element in robot_element.findall('joint'):
        child_element = joint_element.find('child')
        if child_element is not None:
            joint_by_child_link[child_element.get('link')] = joint_element

    joints_tip_to_base = []
    current_link = tip_link
    while current_link != base_link:
        joint_element = joint_by_child_link.get(current_link)
        if joint_element is None or len(joints_tip_to_base) > len(joint_by_child_link):
            raise ValueError(f'link {base_link} is not an ancestor of link {tip_link} '
                             f'(the walk up from {tip_link} stopped at {current_link})')
        joints_tip_to_base.append(_joint_from_element(joint_element))
        parent_element = joint_element.find('parent')
        if parent_element is None:
            raise ValueError(
                f'joint {joint_element.get("name")} has no <parent> element')
        current_link = parent_element.get('link')
    joints_tip_to_base.reverse()
    return KinematicChain(joints_tip_to_base)
