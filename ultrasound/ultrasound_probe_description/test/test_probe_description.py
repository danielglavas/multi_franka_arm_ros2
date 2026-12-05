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
Tests of the placeholder probe description (P1-T2).

The URDF is processed from the installed share directory. Every expected value is computed here
from the geometry YAML with numpy, independently of the xacro expressions, then compared with
what the processed URDF and the installed STL files contain.
"""

import copy
import importlib.util
import math
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro
import yaml

PACKAGE_NAME = 'ultrasound_probe_description'
SHARE_DIRECTORY = Path(get_package_share_directory(PACKAGE_NAME))
TOP_LEVEL_XACRO = SHARE_DIRECTORY / 'urdf' / 'panda_probe_sim.urdf.xacro'
GEOMETRY_YAML = SHARE_DIRECTORY / 'config' / 'probe_geometry.yaml'
MESH_DIRECTORY = SHARE_DIRECTORY / 'meshes' / 'visual'
MESH_NAMES = ('probe_mount.stl', 'probe.stl', 'camera.stl')
GENERATOR_SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / \
    'generate_placeholder_meshes.py'

# R0 turns camera axes into probe_mount axes before the tilt. Its columns are camera x, y, z
# written in probe_mount axes, which are mount z, mount x and mount y.
CAMERA_UNTILTED_ROTATION = np.array([[0.0, 1.0, 0.0],
                                     [0.0, 0.0, 1.0],
                                     [1.0, 0.0, 0.0]])


# ----------------------------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------------------------

def load_geometry():
    """Return the geometry YAML (installed copy) as nested dictionaries."""
    with open(GEOMETRY_YAML, encoding='utf-8') as geometry_file:
        return yaml.safe_load(geometry_file)


def process_urdf(probe):
    """Process the top-level xacro with probe:=true or false and return the URDF text."""
    mappings = {'probe': 'true' if probe else 'false'}
    return xacro.process_file(str(TOP_LEVEL_XACRO), mappings=mappings).toxml()


def rotation_x(angle):
    """Rotation matrix about x by angle (radians)."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_y(angle):
    """Rotation matrix about y by angle (radians)."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotation_z(angle):
    """Rotation matrix about z by angle (radians)."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def origin_to_matrix(origin_element):
    """
    Turn a URDF origin element into a 4x4 transform.

    URDF rpy means fixed-axis rotations: R = Rz(yaw) * Ry(pitch) * Rx(roll).
    """
    xyz = [float(value) for value in origin_element.get('xyz', '0 0 0').split()]
    roll, pitch, yaw = [float(value) for value in origin_element.get('rpy', '0 0 0').split()]
    transform = np.eye(4)
    transform[:3, :3] = rotation_z(yaw) @ rotation_y(pitch) @ rotation_x(roll)
    transform[:3, 3] = xyz
    return transform


def transform_between_links(urdf_root, ancestor_link, descendant_link):
    """Return the 4x4 pose of descendant_link in ancestor_link, chained over fixed joints."""
    joint_of_child = {}
    for joint in urdf_root.findall('joint'):
        joint_of_child[joint.find('child').get('link')] = joint
    transform = np.eye(4)
    link = descendant_link
    while link != ancestor_link:
        joint = joint_of_child[link]
        transform = origin_to_matrix(joint.find('origin')) @ transform
        link = joint.find('parent').get('link')
    return transform


def parse_urdf(probe=True):
    """Return the root element of the processed URDF."""
    return ElementTree.fromstring(process_urdf(probe))


def pivot_point(geometry):
    """Return P, the camera pivot edge point in probe_mount, from the YAML values."""
    return np.array([
        0.0,
        geometry['probe']['size_y_m'] / 2 + geometry['camera']['gap_to_probe_y_m'],
        geometry['mount']['thickness_z_m'] + geometry['camera']['drop_below_mount_z_m'],
    ])


def read_stl_triangles(stl_path):
    """Read a binary STL file and return its vertices as a float64 array (N, 3, 3)."""
    # Checks the file size is 84 + 50 * triangle count and the 80-byte header does not start
    # with b'solid' (RViz would then treat the file as ASCII).
    data = Path(stl_path).read_bytes()
    assert len(data) >= 84
    assert not data[:80].startswith(b'solid')
    count = struct.unpack('<I', data[80:84])[0]
    assert len(data) == 84 + 50 * count
    record = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    triangles = np.frombuffer(data, dtype=record, count=count, offset=84)
    assert count > 0
    return triangles['vertices'].astype(np.float64)


def signed_volume(triangles):
    """Return the signed volume, the sum of a . (b x c) / 6 over all triangles."""
    return float(np.sum(np.einsum('ij,ij->i', triangles[:, 0],
                                  np.cross(triangles[:, 1], triangles[:, 2]))) / 6.0)


def load_generator_module():
    """Import scripts/generate_placeholder_meshes.py from the source tree."""
    specification = importlib.util.spec_from_file_location('generate_placeholder_meshes',
                                                           GENERATOR_SCRIPT)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


# ----------------------------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------------------------

def test_probe_links_exist_only_when_probe_is_enabled():
    """Test 1: the three links exist with probe:=true, none with probe:=false, no hand."""
    probe_links = {'probe_mount', 'probe_tip', 'camera_link'}
    links_with_probe = {link.get('name') for link in parse_urdf(True).findall('link')}
    links_without_probe = {link.get('name') for link in parse_urdf(False).findall('link')}
    assert probe_links <= links_with_probe
    assert not probe_links & links_without_probe
    for link_names in (links_with_probe, links_without_probe):
        assert not [name for name in link_names if 'hand' in name or 'finger' in name]


def test_probe_tip_pose_relative_to_flange():
    """Test 2: probe_tip is on the flange axis, one mount thickness plus probe height out."""
    geometry = load_geometry()
    yaw = math.radians(geometry['mount']['yaw_on_flange_deg'])
    expected_z = geometry['mount']['thickness_z_m'] + geometry['probe']['size_z_m']
    pose = transform_between_links(parse_urdf(), 'panda_link8', 'probe_tip')
    assert pose[:3, 3] == pytest.approx([0.0, 0.0, expected_z], abs=1e-9)
    assert pose[:3, 2] == pytest.approx([0.0, 0.0, 1.0], abs=1e-9)
    assert pose[:3, 0] == pytest.approx(rotation_z(yaw) @ np.array([1.0, 0.0, 0.0]), abs=1e-9)


def test_camera_rotation_relative_to_mount():
    """Test 3: camera x leans toward the probe by the tilt angle, full rotation matches."""
    geometry = load_geometry()
    tilt_deg = geometry['camera']['tilt_about_x_deg']
    pose = transform_between_links(parse_urdf(), 'probe_mount', 'camera_link')
    camera_x_in_mount = pose[:3, 0]
    angle_to_mount_z_deg = math.degrees(math.acos(camera_x_in_mount[2]))
    assert angle_to_mount_z_deg == pytest.approx(tilt_deg, abs=0.01)
    assert camera_x_in_mount[1] < 0.0
    expected_rotation = rotation_x(math.radians(tilt_deg)) @ CAMERA_UNTILTED_ROTATION
    assert pose[:3, :3] == pytest.approx(expected_rotation, abs=1e-9)


def test_camera_pivot_edge_and_gap():
    """Test 4: the camera box corner (-d/2, 0, -h/2) sits at P, and the gap is as in the YAML."""
    geometry = load_geometry()
    camera = geometry['camera']
    pose = transform_between_links(parse_urdf(), 'probe_mount', 'camera_link')
    corner_in_camera = np.array([-camera['depth_m'] / 2, 0.0, -camera['height_m'] / 2, 1.0])
    pivot = pivot_point(geometry)
    assert (pose @ corner_in_camera)[:3] == pytest.approx(pivot, abs=1e-9)
    assert pivot[1] - geometry['probe']['size_y_m'] / 2 == pytest.approx(
        camera['gap_to_probe_y_m'], abs=1e-9)
    # The camera centre is P + Rx(tilt) * (0, h/2, d/2).
    tilt = math.radians(camera['tilt_about_x_deg'])
    expected_center = pivot + rotation_x(tilt) @ np.array(
        [0.0, camera['height_m'] / 2, camera['depth_m'] / 2])
    assert pose[:3, 3] == pytest.approx(expected_center, abs=1e-9)


def solid_box_inertia(mass, size_a, size_b, size_c):
    """Return the diagonal inertia of a solid box with sizes a, b, c along x, y, z."""
    return np.diag([mass * (size_b**2 + size_c**2) / 12,
                    mass * (size_a**2 + size_c**2) / 12,
                    mass * (size_a**2 + size_b**2) / 12])


def test_masses_and_inertia():
    """Test 5: masses match the YAML and sum to 1 kg, inertia is the solid-box formula."""
    geometry = load_geometry()
    mount, probe, camera = geometry['mount'], geometry['probe'], geometry['camera']
    pivot = pivot_point(geometry)
    block_max_y = pivot[1] + camera['height_m']
    block_min_y = -mount['extent_minus_y_m']
    expected = {
        'probe_mount': (
            mount['mass_kg'],
            solid_box_inertia(mount['mass_kg'], mount['width_x_m'], block_max_y - block_min_y,
                              mount['thickness_z_m']),
            [0.0, (block_max_y + block_min_y) / 2, mount['thickness_z_m'] / 2]),
        'probe_tip': (
            probe['mass_kg'],
            solid_box_inertia(probe['mass_kg'], probe['size_x_m'], probe['size_y_m'],
                              probe['size_z_m']),
            [0.0, 0.0, -probe['size_z_m'] / 2]),
        'camera_link': (
            camera['mass_kg'],
            solid_box_inertia(camera['mass_kg'], camera['depth_m'], camera['width_m'],
                              camera['height_m']),
            [0.0, 0.0, 0.0]),
    }
    urdf_root = parse_urdf()
    total_mass = 0.0
    for link in urdf_root.findall('link'):
        name = link.get('name')
        if name not in expected:
            continue
        expected_mass, expected_inertia, expected_center = expected[name]
        inertial = link.find('inertial')
        mass = float(inertial.find('mass').get('value'))
        assert mass == pytest.approx(expected_mass, abs=1e-12)
        total_mass += mass
        center = [float(value) for value in inertial.find('origin').get('xyz').split()]
        assert center == pytest.approx(expected_center, abs=1e-9)
        values = inertial.find('inertia')
        inertia = np.array([
            [float(values.get(key)) for key in ('ixx', 'ixy', 'ixz')],
            [float(values.get(key)) for key in ('ixy', 'iyy', 'iyz')],
            [float(values.get(key)) for key in ('ixz', 'iyz', 'izz')],
        ])
        assert inertia == pytest.approx(expected_inertia, abs=1e-12)
        assert np.all(np.linalg.eigvalsh(inertia) > 0.0)
    assert total_mass == pytest.approx(1.0, abs=0.01)


def expected_mesh_properties(geometry):
    """Return {mesh name: (volume, bounding box minimum, bounding box maximum)} from the YAML."""
    mount, probe, camera = geometry['mount'], geometry['probe'], geometry['camera']
    tilt = math.radians(camera['tilt_about_x_deg'])
    pivot = pivot_point(geometry)
    height, thickness = camera['height_m'], mount['thickness_z_m']
    drop = camera['drop_below_mount_z_m']
    block_max_y = pivot[1] + height
    block_min_y = -mount['extent_minus_y_m']
    block_volume = mount['width_x_m'] * (block_max_y - block_min_y) * thickness
    # The wedge cross-section has two parallel vertical sides, 'drop' long at P_y and
    # 'drop + h sin(tilt)' long at P_y + h cos(tilt). Area = mean side length * distance.
    wedge_area = (2 * drop + height * math.sin(tilt)) / 2 * height * math.cos(tilt)
    wedge_volume = wedge_area * camera['width_m']
    half_mount_x = max(mount['width_x_m'], camera['width_m']) / 2
    return {
        'probe_mount.stl': (
            block_volume + wedge_volume,
            np.array([-half_mount_x, block_min_y, 0.0]),
            np.array([half_mount_x,
                      max(block_max_y, pivot[1] + height * math.cos(tilt)),
                      pivot[2] + height * math.sin(tilt)])),
        'probe.stl': (
            probe['size_x_m'] * probe['size_y_m'] * probe['size_z_m'],
            -np.array([probe['size_x_m'], probe['size_y_m'], probe['size_z_m']]) / 2,
            np.array([probe['size_x_m'], probe['size_y_m'], probe['size_z_m']]) / 2),
        'camera.stl': (
            camera['depth_m'] * camera['width_m'] * height,
            -np.array([camera['depth_m'], camera['width_m'], height]) / 2,
            np.array([camera['depth_m'], camera['width_m'], height]) / 2),
    }


@pytest.mark.parametrize('mesh_name', MESH_NAMES)
def test_mesh_is_closed_outward_and_has_expected_size(mesh_name):
    """Test 6: closed surface, outward winding, expected volume and bounding box."""
    expected_volume, expected_minimum, expected_maximum = expected_mesh_properties(
        load_geometry())[mesh_name]
    triangles = read_stl_triangles(MESH_DIRECTORY / mesh_name)

    # Every edge belongs to exactly two triangles. Vertices are matched at 1e-10 m.
    def vertex_key(vertex):
        return tuple(int(round(coordinate * 1e10)) for coordinate in vertex)

    undirected_edge_count = {}
    directed_edges = set()
    for triangle in triangles:
        keys = [vertex_key(vertex) for vertex in triangle]
        for start, end in ((0, 1), (1, 2), (2, 0)):
            edge = frozenset((keys[start], keys[end]))
            undirected_edge_count[edge] = undirected_edge_count.get(edge, 0) + 1
            assert (keys[start], keys[end]) not in directed_edges, 'two triangles disagree'
            directed_edges.add((keys[start], keys[end]))
    assert set(undirected_edge_count.values()) == {2}

    volume = signed_volume(triangles)
    assert volume > 0.0
    assert volume == pytest.approx(expected_volume, abs=1e-9)
    vertices = triangles.reshape(-1, 3)
    assert vertices.min(axis=0) == pytest.approx(expected_minimum, abs=1e-6)
    assert vertices.max(axis=0) == pytest.approx(expected_maximum, abs=1e-6)


def test_mesh_references_have_no_scale_and_resolve():
    """Test 7: no mesh has a scale attribute, every package path resolves to an existing file."""
    meshes = list(parse_urdf().iter('mesh'))
    own_meshes = [mesh for mesh in meshes
                  if mesh.get('filename').startswith(f'package://{PACKAGE_NAME}/')]
    assert len(own_meshes) == 3
    for mesh in meshes:
        assert mesh.get('scale') is None, mesh.get('filename')
        filename = mesh.get('filename')
        assert filename.startswith('package://')
        package_name, relative_path = filename[len('package://'):].split('/', 1)
        resolved = Path(get_package_share_directory(package_name)) / relative_path
        assert resolved.is_file(), f'{filename} does not resolve to a file'


def test_no_colon_followed_by_space_in_urdf_comments():
    """Test 8: ROS launch parses robot_description as YAML, so comments must not have ': '."""
    for comment in re.findall(r'<!--(.*?)-->', process_urdf(True), flags=re.DOTALL):
        assert ': ' not in comment, f'colon and space in comment {comment!r}'


def test_installed_meshes_match_generator_output(tmp_path):
    """Test 9: the generator run on the YAML reproduces the installed STL files exactly."""
    generator = load_generator_module()
    assert generator.main(['--config', str(GEOMETRY_YAML), '--output-dir', str(tmp_path)]) == 0
    for mesh_name in MESH_NAMES:
        assert (tmp_path / mesh_name).read_bytes() == (MESH_DIRECTORY / mesh_name).read_bytes(), \
            f'{mesh_name} is out of date, run scripts/generate_placeholder_meshes.py'


def test_generator_rejects_bad_geometry():
    """Test 10: tilt of -1 and 45 degrees and a zero probe size raise ValueError."""
    generator = load_generator_module()
    geometry = load_geometry()
    assert set(generator.generate_meshes(geometry)) == set(MESH_NAMES)

    for bad_tilt_deg in (-1.0, 45.0):
        bad_geometry = copy.deepcopy(geometry)
        bad_geometry['camera']['tilt_about_x_deg'] = bad_tilt_deg
        with pytest.raises(ValueError, match='tilt_about_x_deg'):
            generator.generate_meshes(bad_geometry)

    bad_geometry = copy.deepcopy(geometry)
    bad_geometry['probe']['size_x_m'] = 0.0
    with pytest.raises(ValueError, match='size_x_m'):
        generator.generate_meshes(bad_geometry)
