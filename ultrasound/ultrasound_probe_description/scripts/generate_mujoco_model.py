#!/usr/bin/env python3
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
Generate the MuJoCo model of the Panda with the placeholder probe (P1-T3).

MuJoCo does not read the URDF, it loads its own model file (MJCF). This script takes Franka's
gripper-less model panda_ng.xml and scene_ng.xml and writes copies with the probe mount, the
probe and the camera added to panda_link8. The sizes, masses and angles come from
config/probe_geometry.yaml, the same file urdf/probe.xacro reads, so the URDF and the MuJoCo
model cannot disagree. The geometry is described in docs/project/briefs/P1-T2.md ("Derived
values"), the model layout in docs/project/briefs/P1-T3.md.

Usage: generate_mujoco_model.py --panda-model panda_ng.xml --scene scene_ng.xml
                                --config probe_geometry.yaml --arm-xacro panda_arm_sim.urdf.xacro
                                --output-dir DIR

The arm xacro is the source of the Panda joint limits (Franka's MuJoCo file has other ranges).
Franka's panda_arm_sim.urdf.xacro is used, not our own panda_probe_sim.urdf.xacro: ours contains
$(find ultrasound_probe_description), which cannot be resolved while this package is being built
(it is not installed yet). Both use Franka's panda_arm macro, so the limits are the same. If the
arm definition ever moves into our own xacro, the --arm-xacro argument must change.
"""

import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ElementTree

import numpy as np
import xacro

# The mesh generator lives in the same folder. Its YAML loader and its geometry formulas are
# reused here, so no formula exists twice. The folder is added to the import path explicitly,
# because the tests load this file from its path and not as a script.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import generate_placeholder_meshes as mesh_generator  # noqa: E402

# Names the Franka code looks up in the model (franka_hardware robot_sim.cpp), kept unchanged.
END_EFFECTOR_ATTACH_BODY = 'panda_link8'
END_EFFECTOR_SITE = 'panda_ee_site'
FRANKA_SCENE_INCLUDE = 'panda_ng.xml'
GENERATED_PANDA_FILE = 'panda_probe.xml'
GENERATED_SCENE_FILE = 'scene_probe.xml'
WEDGE_MESH_NAME = 'probe_mount_wedge'

# Two values in Franka's panda_ng.xml that differ from the source of its dynamics parameters:
# Gaz et al. 2019, "Dynamic Identification of the Franka Emika Panda Robot With Retrieval of
# Feasible Parameters Using Penalty-Based Optimization", IEEE RA-L 4(4),
# DOI 10.1109/LRA.2019.2931248, Supplementary material (revised October 15th, 2019).
# MuJoCo damping = viscous coefficient f_v, MuJoCo frictionloss = Coulomb coefficient f_c,
# both from Table III. Franka's file uses the column "pi CLS"; two entries are wrong (P1-T3
# addendum B):
#  - panda_joint7 frictionloss: Franka has 1.2109, Table III says 0.2109 (copying error, about
#    6 times too high on the joint that turns the probe).
#  - panda_joint6 damping: Franka has -0.0132, the CLS value of the paper. Negative damping adds
#    energy and is not physical (the paper gives it 12.26 % standard deviation, the least certain
#    value). The physically consistent one-step value "pi OSI" of Table III, 1.6128e-4, is used.
JOINT_DYNAMICS_CORRECTIONS = {
    'panda_joint6': {'damping': 1.6128e-4},
    'panda_joint7': {'frictionloss': 0.2109},
}


# ----------------------------------------------------------------------------------------
# Small maths helpers
# ----------------------------------------------------------------------------------------

def rotation_x(angle):
    """Return the rotation matrix about x by angle (radians)."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_z(angle):
    """Return the rotation matrix about z by angle (radians)."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rotation_to_mujoco_quat(rotation):
    """
    Return the unit quaternion (w, x, y, z) of a 3x3 rotation matrix, with w >= 0.

    MuJoCo writes quaternions with w first. The branch with the largest of w, x, y, z is used
    (Shepperd's method), so the square root never gets a number close to zero.
    For example if the trace is largest, w = sqrt(1 + trace) / 2 and x = (R21 - R12) / (4 w).
    """
    matrix = np.asarray(rotation, dtype=float)
    trace = matrix[0, 0] + matrix[1, 1] + matrix[2, 2]
    if trace >= max(matrix[0, 0], matrix[1, 1], matrix[2, 2]):
        w = math.sqrt(1.0 + trace) / 2.0
        x = (matrix[2, 1] - matrix[1, 2]) / (4.0 * w)
        y = (matrix[0, 2] - matrix[2, 0]) / (4.0 * w)
        z = (matrix[1, 0] - matrix[0, 1]) / (4.0 * w)
    elif matrix[0, 0] >= matrix[1, 1] and matrix[0, 0] >= matrix[2, 2]:
        x = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) / 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / (4.0 * x)
        y = (matrix[0, 1] + matrix[1, 0]) / (4.0 * x)
        z = (matrix[0, 2] + matrix[2, 0]) / (4.0 * x)
    elif matrix[1, 1] >= matrix[2, 2]:
        y = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) / 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / (4.0 * y)
        x = (matrix[0, 1] + matrix[1, 0]) / (4.0 * y)
        z = (matrix[1, 2] + matrix[2, 1]) / (4.0 * y)
    else:
        z = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) / 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / (4.0 * z)
        x = (matrix[0, 2] + matrix[2, 0]) / (4.0 * z)
        y = (matrix[1, 2] + matrix[2, 1]) / (4.0 * z)
    # q and -q are the same rotation. Choose the one with w >= 0.
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    return (w, x, y, z)


def format_numbers(values):
    """Return the numbers as one space-separated string with full float precision (repr)."""
    return ' '.join(repr(float(value)) for value in values)


# ----------------------------------------------------------------------------------------
# Geometry from the YAML (P1-T2 brief, "Derived values")
# ----------------------------------------------------------------------------------------

def probe_frame_poses(config):
    """
    Return {name: (position (3,), rotation (3, 3))} of the three new frames.

    probe_mount is given in panda_link8, probe_tip and camera_link in probe_mount. These are
    the same transforms as the fixed joints of urdf/probe.xacro.
    """
    mount = config['mount']
    probe = config['probe']
    camera = config['camera']
    tilt = math.radians(camera['tilt_about_x_deg'])

    # probe_mount_joint: turned about the flange axis by the yaw angle, no offset.
    mount_pose = (np.zeros(3), rotation_z(math.radians(mount['yaw_on_flange_deg'])))

    # probe_tip_joint: one mount thickness plus one probe height out along z, no rotation.
    tip_pose = (np.array([0.0, 0.0, mount['thickness_z_m'] + probe['size_z_m']]), np.eye(3))

    # camera_link_joint: centre = P + Rx(tilt) * (0, h/2, d/2), with P the pivot edge point,
    # h the camera height and d the camera depth.
    pivot = mesh_generator.pivot_point_in_mount(config)
    camera_centre = pivot + rotation_x(tilt) @ np.array(
        [0.0, camera['height_m'] / 2, camera['depth_m'] / 2])
    # Rotation = Rx(tilt) * R0. The columns of R0 are camera x, y, z written in probe_mount
    # axes: camera x = mount z, camera y = mount x, camera z = mount y.
    untilted_rotation = np.array([[0.0, 1.0, 0.0],
                                  [0.0, 0.0, 1.0],
                                  [1.0, 0.0, 0.0]])
    camera_pose = (camera_centre, rotation_x(tilt) @ untilted_rotation)

    return {'probe_mount': mount_pose, 'probe_tip': tip_pose, 'camera_link': camera_pose}


def wedge_vertices(config):
    """
    Return the 8 corners of the wedge prism, shape (8, 3), in probe_mount coordinates.

    The cross-section polygon in (y, z) comes from wedge_polygon_yz. It is placed at
    x = -w/2 and at x = +w/2, with w the camera width, exactly as in probe_mount.stl.
    """
    half_width = config['camera']['width_m'] / 2
    polygon = mesh_generator.wedge_polygon_yz(config)
    corners = []
    for x_value in (-half_width, half_width):
        for y_value, z_value in polygon:
            corners.append([x_value, y_value, z_value])
    return np.array(corners, dtype=float)


def solid_box_diagonal_inertia(mass, size_x, size_y, size_z):
    """
    Return (Ixx, Iyy, Izz) of a solid box with sizes a, b, c along x, y, z.

    Ixx = m (b^2 + c^2) / 12, Iyy = m (a^2 + c^2) / 12, Izz = m (a^2 + b^2) / 12 (P1-T2 brief).
    """
    return (mass * (size_y**2 + size_z**2) / 12,
            mass * (size_x**2 + size_z**2) / 12,
            mass * (size_x**2 + size_y**2) / 12)


# ----------------------------------------------------------------------------------------
# Building the MJCF elements
# ----------------------------------------------------------------------------------------

def make_box_geom(name, geom_class, centre, full_size, material=None):
    """
    Return a <geom> box. MuJoCo's box size is HALF the edge length, so full_size is halved.

    geom_class is Franka's default class 'visual' or 'collision'. Its mesh type is overridden
    by type="box".
    """
    geom = ElementTree.Element('geom', {
        'name': name,
        'class': geom_class,
        'type': 'box',
        'pos': format_numbers(centre),
        'size': format_numbers(np.asarray(full_size, dtype=float) / 2),
    })
    if material is not None:
        geom.set('material', material)
    return geom


def make_inertial(mass, centre, box_size):
    """Return an <inertial> element: a solid box of this mass and size centred at centre."""
    inertia = solid_box_diagonal_inertia(mass, *box_size)
    return ElementTree.Element('inertial', {
        'pos': format_numbers(centre),
        'mass': repr(float(mass)),
        'diaginertia': format_numbers(inertia),
    })


def make_body(name, pose):
    """Return an empty <body> with the pose (position, rotation) and gravity compensation."""
    position, rotation = pose
    return ElementTree.Element('body', {
        'name': name,
        'pos': format_numbers(position),
        'quat': format_numbers(rotation_to_mujoco_quat(rotation)),
        'gravcomp': '1',
    })


def build_probe_body(config):
    """
    Return the probe_mount <body> with its two child bodies probe_tip and camera_link.

    The panda_ee_site is not part of it, add_probe_to_panda_model moves it into probe_tip.
    Every inertial is the one of urdf/probe.xacro (solid box, box centre as inertial origin).
    """
    mesh_generator.validate_config(config)
    mount = config['mount']
    probe = config['probe']
    camera = config['camera']
    poses = probe_frame_poses(config)

    # --- probe_mount: the block (visual + collision) and the wedge (visual only).
    block_centre, block_size = mesh_generator.mount_block_center_and_size(config)
    mount_body = make_body('probe_mount', poses['probe_mount'])
    mount_body.append(make_inertial(mount['mass_kg'], block_centre, block_size))
    mount_body.append(make_box_geom('probe_mount_block_visual', 'visual', block_centre,
                                    block_size, 'off_white'))
    mount_body.append(ElementTree.Element('geom', {
        'name': 'probe_mount_wedge_visual', 'class': 'visual', 'type': 'mesh',
        'mesh': WEDGE_MESH_NAME, 'material': 'off_white'}))
    mount_body.append(make_box_geom('probe_mount_collision', 'collision', block_centre,
                                    block_size))

    # --- probe_tip: the probe box hangs from the frame back toward the mount, so its centre
    # is half a probe height behind the tip along z.
    probe_size = (probe['size_x_m'], probe['size_y_m'], probe['size_z_m'])
    probe_centre = (0.0, 0.0, -probe['size_z_m'] / 2)
    tip_body = make_body('probe_tip', poses['probe_tip'])
    tip_body.append(make_inertial(probe['mass_kg'], probe_centre, probe_size))
    tip_body.append(make_box_geom('probe_visual', 'visual', probe_centre, probe_size,
                                  'light_blue'))
    tip_body.append(make_box_geom('probe_collision', 'collision', probe_centre, probe_size))
    mount_body.append(tip_body)

    # --- camera_link: the box is centred on the frame, sizes (d, w, h) along camera x, y, z.
    camera_size = (camera['depth_m'], camera['width_m'], camera['height_m'])
    camera_body = make_body('camera_link', poses['camera_link'])
    camera_body.append(make_inertial(camera['mass_kg'], (0.0, 0.0, 0.0), camera_size))
    camera_body.append(make_box_geom('camera_visual', 'visual', (0.0, 0.0, 0.0), camera_size,
                                     'black'))
    camera_body.append(make_box_geom('camera_collision', 'collision', (0.0, 0.0, 0.0),
                                     camera_size))
    mount_body.append(camera_body)
    return mount_body


def find_body(root, body_name):
    """Return the first <body> with this name anywhere below root, or None."""
    for body in root.iter('body'):
        if body.get('name') == body_name:
            return body
    return None


def get_or_create_child(parent, tag):
    """Return the first child element with this tag, creating an empty one if there is none."""
    child = parent.find(tag)
    if child is None:
        child = ElementTree.SubElement(parent, tag)
    return child


def add_probe_to_panda_model(panda_root, config, panda_model_directory):
    """
    Change Franka's model in place to carry the probe and return it. Raises ValueError.

    Steps (P1-T3 brief, "Behaviour"): check the model, build the probe subtree, move the end
    effector site into probe_tip, add the wedge mesh and the contact exclusion, and make
    meshdir absolute (MuJoCo resolves it relative to the model file, which is in another place).
    """
    # Step 1: the checks, so a wrong model fails with a clear message and nothing is changed.
    link8 = find_body(panda_root, END_EFFECTOR_ATTACH_BODY)
    if link8 is None:
        raise ValueError(f'the model has no body {END_EFFECTOR_ATTACH_BODY}')
    if link8.find('body') is not None:
        raise ValueError(f'{END_EFFECTOR_ATTACH_BODY} already carries an end effector')
    end_effector_site = link8.find(f"site[@name='{END_EFFECTOR_SITE}']")
    if end_effector_site is None:
        raise ValueError(f'{END_EFFECTOR_ATTACH_BODY} has no site {END_EFFECTOR_SITE}')
    compiler = panda_root.find('compiler')
    if compiler is None or compiler.get('meshdir') is None:
        raise ValueError('the model has no <compiler meshdir>')
    assets_directory = (Path(panda_model_directory) / compiler.get('meshdir')).resolve()
    if not assets_directory.is_dir():
        raise ValueError(f'the mesh folder {assets_directory} does not exist')

    # Step 2: build the probe subtree (also validates the config).
    probe_body = build_probe_body(config)

    # Step 3: move the end effector site from panda_link8 to probe_tip, at the tip frame origin.
    link8.remove(end_effector_site)
    end_effector_site.set('pos', '0 0 0')
    probe_body.find("body[@name='probe_tip']").append(end_effector_site)
    link8.append(probe_body)

    # Step 4: the wedge mesh, given by its 8 corner points (MuJoCo reads only binary STL).
    asset = get_or_create_child(panda_root, 'asset')
    ElementTree.SubElement(asset, 'mesh', {
        'name': WEDGE_MESH_NAME,
        'vertex': format_numbers(wedge_vertices(config).reshape(-1)),
    })

    # Step 5: probe_mount touches panda_link7 at the flange, so the pair must not collide.
    contact = get_or_create_child(panda_root, 'contact')
    ElementTree.SubElement(contact, 'exclude', {'body1': 'panda_link7', 'body2': 'probe_mount'})

    # Step 6: absolute mesh folder.
    compiler.set('meshdir', str(assets_directory))
    return panda_root


def urdf_joint_limits(urdf_root):
    """
    Return {joint name: (lower, upper)} in radians for every revolute joint with a <limit>.

    urdf_root is the root element of a processed URDF.
    """
    limits = {}
    for joint in urdf_root.iter('joint'):
        limit = joint.find('limit')
        if joint.get('type') == 'revolute' and limit is not None:
            limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    return limits


def apply_joint_limits(panda_root, joint_limits):
    """
    Set the range of panda_joint1 to panda_joint7 in the MJCF to the given limits, return it.

    Franka's panda_ng.xml carries ranges that look like the FR3's, but the lab robot is a Panda
    and MoveIt plans with the URDF limits. If MuJoCo enforced other ranges, plans could be blocked
    in simulation or the simulation could reach poses the real robot cannot (P1-T3 addendum A).
    Raises ValueError if one of the seven joints is missing in the MJCF or in joint_limits;
    nothing is changed in that case.
    """
    arm_joint_names = [f'panda_joint{index}' for index in range(1, 8)]
    mjcf_joints = {joint.get('name'): joint for joint in panda_root.iter('joint')}
    for name in arm_joint_names:
        if name not in mjcf_joints:
            raise ValueError(f'the MuJoCo model has no joint {name}')
        if name not in joint_limits:
            raise ValueError(f'the URDF has no revolute joint {name} with a limit')
    for name, joint in mjcf_joints.items():
        if name in joint_limits:
            joint.set('range', format_numbers(joint_limits[name]))
    return panda_root


def apply_joint_dynamics_corrections(panda_root, corrections):
    """
    Set the given attributes on the named <joint> elements of the MJCF and return it.

    corrections is {joint name: {attribute: value}}, see JOINT_DYNAMICS_CORRECTIONS for the
    reasons. Raises ValueError if a joint is missing; nothing is changed in that case.
    """
    mjcf_joints = {joint.get('name'): joint for joint in panda_root.iter('joint')}
    for name in corrections:
        if name not in mjcf_joints:
            raise ValueError(f'the MuJoCo model has no joint {name}')
    for name, attributes in corrections.items():
        for attribute, value in attributes.items():
            mjcf_joints[name].set(attribute, repr(float(value)))
    return panda_root


def read_urdf_from_xacro(xacro_path):
    """
    Process the arm xacro without gripper and return the URDF root element.

    Raises ValueError with the path if xacro fails for any reason.
    """
    try:
        urdf_text = xacro.process_file(str(xacro_path), mappings={'hand': 'false'}).toxml()
        return ElementTree.fromstring(urdf_text)
    except Exception as error:  # xacro raises many different exception types
        raise ValueError(f'cannot process {xacro_path}: {error}') from None


def scene_with_probe(scene_root):
    """Change Franka's scene to include panda_probe.xml instead of panda_ng.xml, return it."""
    for include in scene_root.iter('include'):
        if include.get('file') == FRANKA_SCENE_INCLUDE:
            include.set('file', GENERATED_PANDA_FILE)
            return scene_root
    raise ValueError(f'the scene has no <include file="{FRANKA_SCENE_INCLUDE}"/>')


# ----------------------------------------------------------------------------------------
# Files and command line
# ----------------------------------------------------------------------------------------

def parse_xml_file(path):
    """Return the root element of an XML file. Raises ValueError if it cannot be read."""
    try:
        return ElementTree.parse(path).getroot()
    except (ElementTree.ParseError, OSError) as error:
        raise ValueError(f'cannot read {path}: {error}') from None


def write_model_file(output_path, root, header_comment):
    """Write root as indented UTF-8 XML, preceded by the header comment line."""
    ElementTree.indent(root)
    text = f'<!-- {header_comment} -->\n' + ElementTree.tostring(root, encoding='unicode') + '\n'
    Path(output_path).write_text(text, encoding='utf-8')


def main(argv=None):
    """Read Franka's model, scene and the YAML, write the two generated files. Return exit code."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--panda-model', type=Path, required=True,
                        help="Franka's panda_ng.xml (without gripper)")
    parser.add_argument('--scene', type=Path, required=True, help="Franka's scene_ng.xml")
    parser.add_argument('--config', type=Path, required=True, help='probe_geometry.yaml')
    parser.add_argument('--arm-xacro', type=Path, required=True,
                        # Franka's file, not our panda_probe_sim.urdf.xacro: ours contains
                        # $(find ultrasound_probe_description), which cannot be resolved while
                        # this package is being built (not installed yet). Both use Franka's
                        # panda_arm macro, so the limits are the same. If the arm definition
                        # ever moves into our own xacro, this argument must change.
                        help="Franka's panda_arm_sim.urdf.xacro, the source of the joint limits")
    parser.add_argument('--output-dir', type=Path, required=True,
                        help='directory that receives panda_probe.xml and scene_probe.xml')
    arguments = parser.parse_args(argv)

    try:
        config = mesh_generator.load_config(arguments.config)
        panda_root = add_probe_to_panda_model(
            parse_xml_file(arguments.panda_model), config, arguments.panda_model.resolve().parent)
        # Franka's MJCF has FR3 ranges, the robot is a Panda: use the URDF limits instead.
        panda_root = apply_joint_limits(
            panda_root, urdf_joint_limits(read_urdf_from_xacro(arguments.arm_xacro)))
        # Two friction values of Franka's file are wrong, see JOINT_DYNAMICS_CORRECTIONS.
        panda_root = apply_joint_dynamics_corrections(panda_root, JOINT_DYNAMICS_CORRECTIONS)
        scene_root = scene_with_probe(parse_xml_file(arguments.scene))
    except ValueError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1

    # Only file names are written into the comment, so the same inputs always give the same
    # file, wherever they lie (the tests compare the installed file byte by byte).
    header_comment = (f'generated by generate_mujoco_model.py from {arguments.panda_model.name}, '
                      f'{arguments.config.name} and {arguments.arm_xacro.name}, do not edit')
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    write_model_file(arguments.output_dir / GENERATED_PANDA_FILE, panda_root, header_comment)
    scene_comment = (f'generated by generate_mujoco_model.py from {arguments.scene.name}, '
                     'do not edit')
    write_model_file(arguments.output_dir / GENERATED_SCENE_FILE, scene_root, scene_comment)
    print(f'wrote {arguments.output_dir / GENERATED_PANDA_FILE}')
    print(f'wrote {arguments.output_dir / GENERATED_SCENE_FILE}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
