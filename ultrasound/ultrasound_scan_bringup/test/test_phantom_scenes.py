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
Tests of the MuJoCo phantom scenes, MoveIt's phantom meshes and their generator (P3-T1, P3-T1.1).

The installed scenes scene_phantom_<shape>.xml are loaded with MuJoCo itself (Python package
3.2.x). The main test, "same place", shows that the phantom in MuJoCo and the point cloud of the
node are the same surface: for noise-free cloud points a ray is cast straight down with MuJoCo's
own ray function, starting 2 mm above the point, and it must hit the phantom after 2 mm. The
formulas of the generator script and of synthetic_surfaces.py are written separately, so this
really compares them.

Poses are converted with the pose MuJoCo itself computes for the body panda_link0, which is turned
180 degrees about z against the MuJoCo world.

MoveIt's phantom (planning_scenes/phantom_<shape>.stl, planning_scene_<shape>.yaml) is checked
as a body: closed, outward normals, the right volume, standing on z = 0, and the point cloud lies
a few millimetres on top of it. The installed planning_scene_publisher reads every scene file.
"""

from collections import Counter
import importlib.util
import os
from pathlib import Path
import struct
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
import pytest
from ultrasound_scan_planning.synthetic_surface_publisher import DEFAULT_PARAMETERS
from ultrasound_scan_planning.synthetic_surfaces import (
    add_gaussian_noise, sample_surface, SHAPES, SurfaceSettings)
import yaml

try:
    import mujoco
    MUJOCO_IMPORT_ERROR = None
except ImportError as import_error:
    mujoco = None
    MUJOCO_IMPORT_ERROR = import_error

INSTALL_HINT = ('MuJoCo Python package missing. '
                'Install with: python3 -m pip install --user mujoco==3.2.0')

BRINGUP_SHARE = Path(get_package_share_directory('ultrasound_scan_bringup'))
PROBE_MUJOCO_DIRECTORY = Path(get_package_share_directory('ultrasound_probe_description')) / \
    'mujoco'
PROBE_SCENE = PROBE_MUJOCO_DIRECTORY / 'scene_probe.xml'
PROBE_PANDA_MODEL = PROBE_MUJOCO_DIRECTORY / 'panda_probe.xml'
PHANTOM_SCENE_DIRECTORY = BRINGUP_SHARE / 'mujoco'
MOVEIT_SCENE_DIRECTORY = BRINGUP_SHARE / 'planning_scenes'
SYNTHETIC_SURFACE_YAML = BRINGUP_SHARE / 'config' / 'synthetic_surface.yaml'
PLANNING_SCENE_YAML = BRINGUP_SHARE / 'config' / 'planning_scene.yaml'
GENERATOR_SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / \
    'generate_phantom_scenes.py'

RAY_START_HEIGHT_M = 0.002          # rays start this far above the cloud point
RAY_DISTANCE_TOLERANCE_M = 0.00005  # 0.05 mm
EDGE_MARGIN_M = 0.001               # cloud points nearer than 1 mm to the footprint edge: skipped
RAY_TEST_SPACING_M = 0.004          # spacing of the cloud for the ray test

# The scale of the YAML (0.95) and the checks on MoveIt's bodies (all in metres).
MOVEIT_PHANTOM_SCALE = 0.95
CLOUD_GAP_MIN_M = 0.0025            # noise-free cloud: at least 2.5 mm above MoveIt's body ...
CLOUD_GAP_MAX_M = 0.0075            # ... and at most 7.5 mm
MAX_NOISY_POINTS_BELOW_BODY = 5     # noisy cloud: at most this many points inside the body
SCALE_ONE_TOLERANCE_M = 0.0005      # with scale 1.0 the cloud is this close to the body
# 0.5 mm because the flat facets of the ellipsoid mesh lie up to 0.36 mm inside the true surface;
# with scale 0.95 the gap is 3 mm or more, so 0.5 mm still tells the two scales apart.
DISTANCE_CHUNK_SIZE = 2000          # points per block when the distances are computed

# One record of a binary STL file: normal, 3 vertices (float32, little-endian), attribute count.
STL_RECORD_DTYPE = np.dtype([('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)),
                             ('attribute', '<u2')])


@pytest.fixture(autouse=True)
def require_mujoco_package():
    """Fail every test with the install command if the MuJoCo Python package is missing."""
    if mujoco is None:
        pytest.fail(f'{INSTALL_HINT} ({MUJOCO_IMPORT_ERROR})', pytrace=False)


def load_generator_module():
    """Import scripts/generate_phantom_scenes.py from the source tree."""
    specification = importlib.util.spec_from_file_location('generate_phantom_scenes',
                                                           GENERATOR_SCRIPT)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def scene_path(shape):
    """Return the path of the installed phantom scene of a shape."""
    return PHANTOM_SCENE_DIRECTORY / f'scene_phantom_{shape}.xml'


def read_yaml_parameters(yaml_path):
    """Return the ros__parameters of the synthetic_surface_publisher node in a YAML file."""
    with open(yaml_path, encoding='utf-8') as yaml_file:
        return yaml.safe_load(yaml_file)['synthetic_surface_publisher']['ros__parameters']


def write_config_yaml(path, parameters, scale_sections=None):
    """
    Write a config YAML like synthetic_surface.yaml with the given node parameters; return path.

    scale_sections are the further top-level entries (the scale section); None means the normal
    section with the scale 0.95, {} means no scale section at all.
    """
    if scale_sections is None:
        scale_sections = {'generate_phantom_scenes': {
            'ros__parameters': {'moveit_phantom_scale': MOVEIT_PHANTOM_SCALE}}}
    path.write_text(yaml.safe_dump(
        {'synthetic_surface_publisher': {'ros__parameters': parameters}, **scale_sections}),
        encoding='utf-8')
    return path


def surface_settings_from(parameters):
    """Return the SurfaceSettings that belong to the parameters of the node."""
    return SurfaceSettings(
        phantom_size_m=tuple(parameters['phantom_size_m']),
        arch_radius_m=parameters['arch_radius_m'],
        arch_ridge_axis=parameters['arch_ridge_axis'],
        cylinder_radius_m=parameters['cylinder_radius_m'],
        cylinder_length_m=parameters['cylinder_length_m'],
        max_slope_deg=parameters['max_slope_deg'])


def name_of(model, object_type, object_id):
    """Return the name of a MuJoCo object (empty string if unnamed)."""
    return mujoco.mj_id2name(model, object_type, object_id) or ''


def names_of(model, object_type, count):
    """Return the sorted names of the first count objects of a type."""
    return sorted(name_of(model, object_type, index) for index in range(count))


def inside_footprint_with_margin(shape, parameters, points_in_phantom_frame):
    """
    Return a boolean array: True for points at least EDGE_MARGIN_M inside the footprint edge.

    Footprints: plane and arched_block |x| <= sx/2, |y| <= sy/2; cylinder |x| <= r, |y| <= L/2;
    ellipsoid_cap (2x/sx)^2 + (2y/sy)^2 <= 1, with the margin taken as a fraction of the smaller
    semi-axis.
    """
    x, y = points_in_phantom_frame[:, 0], points_in_phantom_frame[:, 1]
    size_x, size_y, _ = parameters['phantom_size_m']
    if shape == 'cylinder':
        return ((np.abs(x) <= parameters['cylinder_radius_m'] - EDGE_MARGIN_M)
                & (np.abs(y) <= parameters['cylinder_length_m'] / 2 - EDGE_MARGIN_M))
    if shape == 'ellipsoid_cap':
        radius_fraction = np.hypot(2 * x / size_x, 2 * y / size_y)
        return radius_fraction <= 1.0 - EDGE_MARGIN_M / (min(size_x, size_y) / 2)
    return (np.abs(x) <= size_x / 2 - EDGE_MARGIN_M) & (np.abs(y) <= size_y / 2 - EDGE_MARGIN_M)


def cast_rays_at_phantom(scene_file, shape, cloud_parameters):
    """
    Cast MuJoCo rays at the phantom of a scene file, from above every noise-free cloud point.

    The cloud is the one the node publishes with cloud_parameters (the YAML values) at 4 mm
    spacing, in panda_link0. Each point is moved to the MuJoCo world with the pose MuJoCo computes
    for the body panda_link0, and a ray is cast straight down (world -z) from 2 mm above it.
    Returns (number of rays, list of problems); a problem is a text that names the point.
    """
    model = mujoco.MjModel.from_xml_path(str(scene_file))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'panda_link0')
    base_rotation = data.xmat[base_id].reshape(3, 3)
    base_translation = data.xpos[base_id]
    phantom_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'phantom')
    assert phantom_geom_id >= 0, 'the scene has no geom named phantom'

    points_in_phantom_frame, _ = sample_surface(
        shape, surface_settings_from(cloud_parameters), RAY_TEST_SPACING_M)
    points_in_phantom_frame = points_in_phantom_frame[
        inside_footprint_with_margin(shape, cloud_parameters, points_in_phantom_frame)]
    points_in_panda_link0 = points_in_phantom_frame + np.array(cloud_parameters['base_center_m'])
    # world = R * p + t, with R and t the pose of panda_link0 in the world.
    points_in_world = points_in_panda_link0 @ base_rotation.T + base_translation

    problems = []
    straight_down = np.array([0.0, 0.0, -1.0])
    hit_geom = np.zeros(1, dtype=np.int32)
    for point in points_in_world:
        ray_start = point + np.array([0.0, 0.0, RAY_START_HEIGHT_M])
        distance = mujoco.mj_ray(model, data, ray_start, straight_down, None, 1, -1, hit_geom)
        if hit_geom[0] != phantom_geom_id:
            problems.append(f'ray above {point} hit geom {hit_geom[0]} instead of the phantom')
        elif abs(distance - RAY_START_HEIGHT_M) > RAY_DISTANCE_TOLERANCE_M:
            problems.append(
                f'ray above {point} hit after {distance * 1000:.3f} mm, expected 2 mm')
    return len(points_in_world), problems


# ----------------------------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------------------------

def test_mujoco_package_version():
    """The MuJoCo Python package is 3.2.x, the version of the C library in use."""
    assert mujoco.__version__.startswith('3.2.'), (
        f'MuJoCo {mujoco.__version__} found, 3.2.x needed. '
        'Install with: python3 -m pip install --user mujoco==3.2.0')


@pytest.mark.parametrize('shape', SHAPES)
def test_scene_loads_with_one_more_body_and_no_contact(shape):
    """Each installed scene loads: one body more than scene_probe.xml, same joints, no contact."""
    probe_model = mujoco.MjModel.from_xml_path(str(PROBE_SCENE))
    model = mujoco.MjModel.from_xml_path(str(scene_path(shape)))
    assert model.nbody == probe_model.nbody + 1
    assert model.njnt == probe_model.njnt
    assert model.nu == probe_model.nu
    assert names_of(model, mujoco.mjtObj.mjOBJ_JOINT, model.njnt) == \
        names_of(probe_model, mujoco.mjtObj.mjOBJ_JOINT, probe_model.njnt)
    assert names_of(model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu) == \
        names_of(probe_model, mujoco.mjtObj.mjOBJ_ACTUATOR, probe_model.nu)

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'phantom')
    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'phantom')
    assert body_id >= 0 and geom_id >= 0
    assert model.geom_bodyid[geom_id] == body_id
    assert model.geom_contype[geom_id] == 0
    assert model.geom_conaffinity[geom_id] == 0


@pytest.mark.parametrize('shape', SHAPES)
def test_phantom_body_has_the_pose_of_panda_link0(shape):
    """The phantom body sits where panda_link0 sits, so geom coordinates are panda_link0 ones."""
    model = mujoco.MjModel.from_xml_path(str(scene_path(shape)))
    phantom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'phantom')
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'panda_link0')
    assert model.body_pos[phantom_id] == pytest.approx(model.body_pos[base_id], abs=1e-12)
    assert model.body_quat[phantom_id] == pytest.approx(model.body_quat[base_id], abs=1e-12)
    assert model.body_parentid[phantom_id] == model.body_parentid[base_id] == 0


@pytest.mark.parametrize('shape', SHAPES)
def test_phantom_is_where_the_cloud_is(shape):
    """Same place: rays from 2 mm above every noise-free cloud point hit the phantom 2 mm away."""
    ray_count, problems = cast_rays_at_phantom(
        scene_path(shape), shape, read_yaml_parameters(SYNTHETIC_SURFACE_YAML))
    assert ray_count > 300, f'only {ray_count} rays, the test would prove little'
    assert problems == [], f'{len(problems)} of {ray_count} rays failed, first: {problems[:3]}'


def test_arched_block_with_ridge_axis_y_is_where_the_cloud_is(tmp_path):
    """Ridge axis y (the arch curves along x): rays from above the cloud still all hit the mesh."""
    # The installed scene covers the YAML default, ridge axis x; this covers the other axis.
    parameters = {**read_yaml_parameters(SYNTHETIC_SURFACE_YAML), 'arch_ridge_axis': 'y'}
    config = write_config_yaml(tmp_path / 'synthetic_surface_ridge_y.yaml', parameters)
    assert run_generator(tmp_path / 'scenes', config=config) == 0

    ray_count, problems = cast_rays_at_phantom(
        tmp_path / 'scenes' / 'scene_phantom_arched_block.xml', 'arched_block', parameters)
    assert ray_count > 300
    assert problems == [], f'{len(problems)} of {ray_count} rays failed, first: {problems[:3]}'


def test_yaml_equals_default_parameters():
    """The YAML of the node repeats exactly the defaults of DEFAULT_PARAMETERS."""
    assert read_yaml_parameters(SYNTHETIC_SURFACE_YAML) == DEFAULT_PARAMETERS


def test_phantom_agrees_with_the_moveit_box_and_contains_every_cloud():
    """The YAML size and place equal the MoveIt phantom box; every noise-free cloud lies in it."""
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    with open(PLANNING_SCENE_YAML, encoding='utf-8') as scene_file:
        scene = yaml.safe_load(scene_file)
    box = next(obj for obj in scene['collision_objects'] if obj['id'] == 'phantom')
    assert scene['frame_id'] == parameters['frame_id']
    assert box['size_m'] == pytest.approx(parameters['phantom_size_m'], abs=1e-12)
    # The MoveIt box is given by its centre, the YAML by the middle of the bottom face.
    box_centre = np.array(parameters['base_center_m']) + np.array(
        [0.0, 0.0, parameters['phantom_size_m'][2] / 2])
    assert box['position_m'] == pytest.approx(box_centre, abs=1e-12)

    lower = box_centre - np.array(box['size_m']) / 2 - 1e-9
    upper = box_centre + np.array(box['size_m']) / 2 + 1e-9
    for shape in SHAPES:
        points, _ = sample_surface(shape, surface_settings_from(parameters),
                                   parameters['point_spacing_m'])
        points = points + np.array(parameters['base_center_m'])
        assert np.all(points >= lower) and np.all(points <= upper), \
            f'{shape}: points outside the MoveIt phantom box'


def moveit_scene_directory_for(output_directory):
    """Return the folder next to output_directory that receives the MoveIt meshes and scenes."""
    output_directory = Path(output_directory)
    return output_directory.parent / f'{output_directory.name}_planning_scenes'


def run_generator(output_directory, config=SYNTHETIC_SURFACE_YAML, scene=PROBE_SCENE,
                  panda_model=PROBE_PANDA_MODEL, planning_scene=PLANNING_SCENE_YAML):
    """
    Run the generator's main with the given inputs and return its exit code.

    The MoveIt meshes and planning scenes go to moveit_scene_directory_for(output_directory).
    """
    return load_generator_module().main([
        '--config', str(config), '--scene', str(scene), '--panda-model', str(panda_model),
        '--output-dir', str(output_directory), '--planning-scene', str(planning_scene),
        '--planning-scene-output-dir', str(moveit_scene_directory_for(output_directory))])


def test_installed_scenes_are_current(tmp_path):
    """A fresh run of the generator on the installed inputs reproduces every installed file."""
    output_directory = tmp_path / 'mujoco'
    assert run_generator(output_directory) == 0
    for shape in SHAPES:
        file_name = f'scene_phantom_{shape}.xml'
        assert (output_directory / file_name).read_bytes() == scene_path(shape).read_bytes(), \
            f'{file_name} is out of date, rebuild the package'
        for file_name in (f'phantom_{shape}.stl', f'planning_scene_{shape}.yaml'):
            fresh_file = moveit_scene_directory_for(output_directory) / file_name
            assert fresh_file.read_bytes() == (MOVEIT_SCENE_DIRECTORY / file_name).read_bytes(), \
                f'{file_name} is out of date, rebuild the package'


def test_generator_output_is_the_same_every_time(tmp_path):
    """Two runs on the same inputs give the same bytes (the STL files are reproducible)."""
    assert run_generator(tmp_path / 'first') == 0
    assert run_generator(tmp_path / 'second') == 0
    for shape in SHAPES:
        for file_name in (f'phantom_{shape}.stl', f'planning_scene_{shape}.yaml'):
            assert (moveit_scene_directory_for(tmp_path / 'first') / file_name).read_bytes() == \
                (moveit_scene_directory_for(tmp_path / 'second') / file_name).read_bytes()


# ----------------------------------------------------------------------------------------
# MoveIt's phantom: STL meshes and planning scenes
# ----------------------------------------------------------------------------------------

def read_binary_stl(stl_path):
    """
    Return (stored normals, triangles) of a binary STL file as float64 arrays (M, 3), (M, 3, 3).

    Fails if the file is too short for its triangle count, has trailing bytes, or starts with
    'solid' (readers would take it for a text STL).
    """
    data = Path(stl_path).read_bytes()
    assert not data.startswith(b'solid'), 'a binary STL must not start with "solid"'
    triangle_count = struct.unpack('<I', data[80:84])[0]
    assert len(data) == 84 + STL_RECORD_DTYPE.itemsize * triangle_count
    records = np.frombuffer(data, dtype=STL_RECORD_DTYPE, count=triangle_count, offset=84)
    return records['normal'].astype(np.float64), records['vertices'].astype(np.float64)


def triangle_normals(triangles):
    """Return the unit normals (b - a) x (c - a) of triangles (M, 3, 3), from the winding."""
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    return normals / np.linalg.norm(normals, axis=1, keepdims=True)


def signed_volume(triangles):
    """
    Return the volume enclosed by a closed triangle mesh, positive for outward winding.

    Every triangle (a, b, c) and the origin form a tetrahedron of volume a . (b x c) / 6; the sum
    over all triangles is the volume, with a negative term where a triangle faces the origin.
    """
    return float(np.sum(np.einsum('ij,ij->i', triangles[:, 0],
                                  np.cross(triangles[:, 1], triangles[:, 2]))) / 6.0)


def exact_volume_of_true_body(shape, parameters):
    """Return the volume of the true phantom body from its formula, in cubic metres."""
    size_x, size_y, size_z = parameters['phantom_size_m']
    if shape == 'plane':
        return size_x * size_y * size_z
    if shape == 'cylinder':
        return np.pi * parameters['cylinder_radius_m'] ** 2 * parameters['cylinder_length_m']
    if shape == 'ellipsoid_cap':
        # half of the ellipsoid with semi-axes sx/2, sy/2, sz: (1/2) (4/3) pi a b c
        return 2.0 / 3.0 * np.pi * (size_x / 2.0) * (size_y / 2.0) * size_z
    # arched_block: straight length times the area under the arch across the block.
    # With half width a and radius R: area = 2a (sz - R) + a sqrt(R^2 - a^2) + R^2 asin(a / R),
    # because the integral of sqrt(R^2 - u^2) from -a to a is a sqrt(R^2 - a^2) + R^2 asin(a / R).
    radius = parameters['arch_radius_m']
    ridge_along_x = parameters['arch_ridge_axis'] == 'x'
    half_width = (size_y if ridge_along_x else size_x) / 2.0
    straight_length = size_x if ridge_along_x else size_y
    area = (2.0 * half_width * (size_z - radius)
            + half_width * np.sqrt(radius ** 2 - half_width ** 2)
            + radius ** 2 * np.arcsin(half_width / radius))
    return straight_length * area


def distance_outside_body(points, triangles):
    """
    Return, for each point (N, 3), its signed distance to a CONVEX closed body, positive outside.

    The distance is the largest signed distance to the planes of the triangles: for a convex body
    the body is the set of points that are behind every plane. A plane through a with unit
    outward normal n has the signed distance n . (p - a).
    """
    normals = triangle_normals(triangles)
    plane_offsets = np.einsum('ij,ij->i', normals, triangles[:, 0])
    distances = np.empty(len(points))
    for start in range(0, len(points), DISTANCE_CHUNK_SIZE):
        block = points[start:start + DISTANCE_CHUNK_SIZE]
        distances_to_planes = block @ normals.T - plane_offsets
        distances[start:start + DISTANCE_CHUNK_SIZE] = distances_to_planes.max(axis=1)
    return distances


def read_phantom_entry(planning_scene_path):
    """Return the entry with the id phantom of a planning scene YAML file."""
    with open(planning_scene_path, encoding='utf-8') as scene_file:
        scene = yaml.safe_load(scene_file)
    return next(entry for entry in scene['collision_objects'] if entry['id'] == 'phantom')


def moveit_body_in_cloud_frame(scene_directory, shape):
    """
    Return the triangles (M, 3, 3) of MoveIt's phantom body in the frame of the cloud.

    The body is placed as its planning scene YAML says: the mesh origin at position_m, identity
    orientation (asserted).
    """
    phantom = read_phantom_entry(Path(scene_directory) / f'planning_scene_{shape}.yaml')
    assert phantom['orientation_xyzw'] == [0.0, 0.0, 0.0, 1.0]
    _, triangles = read_binary_stl(Path(scene_directory) / phantom['mesh_file'])
    return triangles + np.array(phantom['position_m'])


def cloud_in_cloud_frame(shape, parameters, with_noise):
    """Return the points of the cloud the node publishes (N, 3) in the frame of the cloud."""
    points, _ = sample_surface(
        shape, surface_settings_from(parameters), parameters['point_spacing_m'])
    if with_noise:
        points = add_gaussian_noise(points, parameters['noise_std_m'], parameters['random_seed'])
    return points + np.array(parameters['base_center_m'])


@pytest.mark.parametrize('shape', SHAPES)
def test_moveit_mesh_is_a_closed_body_with_outward_normals(shape):
    """Every directed edge occurs once and so does its reverse; positive volume; right size."""
    stored_normals, triangles = read_binary_stl(MOVEIT_SCENE_DIRECTORY / f'phantom_{shape}.stl')

    # The same corner is the same float32 number in every triangle, so equal rows are one vertex.
    _, corner_indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
    corner_indices = corner_indices.reshape(-1, 3)
    directed_edges = Counter()
    for first, second, third in corner_indices:
        directed_edges.update([(first, second), (second, third), (third, first)])
    assert set(directed_edges.values()) == {1}, 'an edge is used by two triangles in one direction'
    missing_reverse = [edge for edge in directed_edges if (edge[1], edge[0]) not in directed_edges]
    assert missing_reverse == [], f'{len(missing_reverse)} edges have no reverse: not closed'

    # The stored normal agrees with the winding, and the volume is positive: outward winding.
    assert np.all(np.einsum('ij,ij->i', stored_normals, triangle_normals(triangles)) > 0.99)
    volume = signed_volume(triangles)
    assert volume > 0.0

    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    expected_volume = MOVEIT_PHANTOM_SCALE ** 3 * exact_volume_of_true_body(shape, parameters)
    assert 0.99 <= volume / expected_volume <= 1.0001, volume / expected_volume


@pytest.mark.parametrize('shape', SHAPES)
def test_moveit_mesh_stands_on_z_zero(shape):
    """The lowest vertex of every MoveIt body is at z = 0 (the middle of the bottom face)."""
    _, triangles = read_binary_stl(MOVEIT_SCENE_DIRECTORY / f'phantom_{shape}.stl')
    assert triangles[:, :, 2].min() == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize('shape', SHAPES)
def test_cloud_lies_on_moveit_body(shape):
    """The noise-free cloud is 2.5 to 7.5 mm above MoveIt's body; the noisy one hardly dips in."""
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    body = moveit_body_in_cloud_frame(MOVEIT_SCENE_DIRECTORY, shape)

    clean_distances = distance_outside_body(cloud_in_cloud_frame(shape, parameters, False), body)
    assert clean_distances.min() >= CLOUD_GAP_MIN_M, clean_distances.min()
    assert clean_distances.max() <= CLOUD_GAP_MAX_M, clean_distances.max()

    noisy_distances = distance_outside_body(cloud_in_cloud_frame(shape, parameters, True), body)
    below_surface = int(np.sum(noisy_distances < 0.0))
    assert below_surface <= MAX_NOISY_POINTS_BELOW_BODY, f'{below_surface} noisy points inside'


@pytest.mark.parametrize('shape', SHAPES)
def test_scale_setting_is_used(tmp_path, shape):
    """With moveit_phantom_scale 1.0 the noise-free cloud is within 0.5 mm of the body."""
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    config = write_config_yaml(
        tmp_path / 'scale_one.yaml', parameters,
        {'generate_phantom_scenes': {'ros__parameters': {'moveit_phantom_scale': 1.0}}})
    output_directory = tmp_path / 'mujoco'
    assert run_generator(output_directory, config=config) == 0

    body = moveit_body_in_cloud_frame(moveit_scene_directory_for(output_directory), shape)
    distances = distance_outside_body(cloud_in_cloud_frame(shape, parameters, False), body)
    assert np.abs(distances).max() <= SCALE_ONE_TOLERANCE_M, np.abs(distances).max()


@pytest.mark.parametrize('shape', SHAPES)
def test_planning_scene_yaml_is_the_template_with_a_mesh_phantom(shape):
    """Frame and table are the template's; the phantom entry is exactly the specified mesh."""
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    scene_path_of_shape = MOVEIT_SCENE_DIRECTORY / f'planning_scene_{shape}.yaml'
    with open(scene_path_of_shape, encoding='utf-8') as scene_file:
        scene = yaml.safe_load(scene_file)
    with open(PLANNING_SCENE_YAML, encoding='utf-8') as template_file:
        template = yaml.safe_load(template_file)

    assert scene['frame_id'] == parameters['frame_id'] == template['frame_id']
    assert list(scene) == list(template)
    assert [entry['id'] for entry in scene['collision_objects']] == \
        [entry['id'] for entry in template['collision_objects']]
    table = next(entry for entry in scene['collision_objects'] if entry['id'] == 'table')
    template_table = next(entry for entry in template['collision_objects']
                          if entry['id'] == 'table')
    assert table == template_table

    template_phantom = next(entry for entry in template['collision_objects']
                            if entry['id'] == 'phantom')
    assert read_phantom_entry(scene_path_of_shape) == {
        'id': 'phantom',
        'shape': 'mesh',
        'mesh_file': f'phantom_{shape}.stl',
        'position_m': parameters['base_center_m'],
        'orientation_xyzw': [0.0, 0.0, 0.0, 1.0],
        'allowed_contact_links': template_phantom['allowed_contact_links'],
    }
    assert (MOVEIT_SCENE_DIRECTORY / f'phantom_{shape}.stl').is_file()


def test_planning_scene_header_names_files_only():
    """The first line says the file is generated and names files, not folders."""
    first_line = (MOVEIT_SCENE_DIRECTORY / 'planning_scene_plane.yaml').read_text(
        encoding='utf-8').splitlines()[0]
    assert first_line == ('# generated by generate_phantom_scenes.py from planning_scene.yaml '
                          'and synthetic_surface.yaml, do not edit')


@pytest.mark.parametrize('shape', SHAPES)
def test_the_real_loader_reads_the_planning_scene(shape):
    """
    The installed planning_scene_publisher reads the scene file and mesh without a complaint.

    It reads the file first and only then waits for move_group's service /get_planning_scene. With
    no move_group it must exit with 1 and report that service as not available, and it must not
    name a bad key. ROS_DOMAIN_ID 99 and ROS_LOCALHOST_ONLY 1 make it impossible to reach a
    running simulation.
    """
    executable = Path(get_package_prefix('ultrasound_scan_execution')) / 'lib' / \
        'ultrasound_scan_execution' / 'planning_scene_publisher'
    assert executable.is_file(), f'{executable} does not exist'
    environment = {**os.environ, 'ROS_DOMAIN_ID': '99', 'ROS_LOCALHOST_ONLY': '1'}
    scene_file = MOVEIT_SCENE_DIRECTORY / f'planning_scene_{shape}.yaml'
    result = subprocess.run(
        [str(executable), '--ros-args', '-p', f'scene_file:={scene_file}',
         '-p', 'service_timeout_s:=0.2'],
        env=environment, capture_output=True, text=True, timeout=30, check=False)
    output = result.stdout + result.stderr
    assert result.returncode == 1, output
    assert '/get_planning_scene' in output and 'not available' in output, output
    assert "key '" not in output, output


def test_generated_header_names_files_only():
    """The first line says the file is generated and names files, not folders."""
    first_line = scene_path('plane').read_text(encoding='utf-8').splitlines()[0]
    assert first_line == ('<!-- generated by generate_phantom_scenes.py from scene_probe.xml, '
                          'panda_probe.xml and synthetic_surface.yaml, do not edit -->')


@pytest.mark.parametrize('case', [
    'missing_config', 'missing_key', 'missing_scene', 'scene_without_include',
    'missing_panda_model', 'no_panda_link0', 'panda_link0_not_in_worldbody',
    'arch_radius_too_small', 'scale_section_missing', 'scale_key_missing', 'scale_zero',
    'scale_negative', 'scale_above_one', 'scale_not_a_number', 'template_missing',
    'template_unreadable', 'template_without_phantom', 'template_with_other_frame'])
def test_generator_error_cases_return_one_and_write_nothing(tmp_path, capsys, case):
    """Each bad input gives exit code 1, a message on stderr, and no output file."""
    inputs = {'config': SYNTHETIC_SURFACE_YAML, 'scene': PROBE_SCENE,
              'panda_model': PROBE_PANDA_MODEL, 'planning_scene': PLANNING_SCENE_YAML}
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    broken = tmp_path / 'broken_inputs'
    broken.mkdir()
    output_directory = tmp_path / 'output'

    def write_yaml(file_name, changed_parameters, scale_sections=None):
        """Write a config YAML with these parameters (and scale sections); return its path."""
        return write_config_yaml(broken / file_name, changed_parameters, scale_sections)

    def write_scale_yaml(scale_section):
        """Write a config YAML whose scale section is the given ros__parameters; return path."""
        return write_yaml('config.yaml', parameters,
                          {'generate_phantom_scenes': {'ros__parameters': scale_section}})

    def write_template(file_name, scene):
        """Write a planning scene template (a dict) and return its path."""
        path = broken / file_name
        path.write_text(yaml.safe_dump(scene), encoding='utf-8')
        return path

    with open(PLANNING_SCENE_YAML, encoding='utf-8') as template_file:
        template = yaml.safe_load(template_file)

    if case == 'missing_config':
        inputs['config'] = broken / 'does_not_exist.yaml'
    elif case == 'missing_key':
        inputs['config'] = write_yaml('config.yaml', {
            key: value for key, value in parameters.items() if key != 'cylinder_radius_m'})
    elif case == 'arch_radius_too_small':
        inputs['config'] = write_yaml('config.yaml', {**parameters, 'arch_radius_m': 0.05})
    elif case == 'scale_section_missing':
        inputs['config'] = write_yaml('config.yaml', parameters, {})
    elif case == 'scale_key_missing':
        inputs['config'] = write_scale_yaml({})
    elif case == 'scale_zero':
        inputs['config'] = write_scale_yaml({'moveit_phantom_scale': 0.0})
    elif case == 'scale_negative':
        inputs['config'] = write_scale_yaml({'moveit_phantom_scale': -0.5})
    elif case == 'scale_above_one':
        inputs['config'] = write_scale_yaml({'moveit_phantom_scale': 1.05})
    elif case == 'scale_not_a_number':
        inputs['config'] = write_scale_yaml({'moveit_phantom_scale': 'big'})
    elif case == 'template_missing':
        inputs['planning_scene'] = broken / 'does_not_exist.yaml'
    elif case == 'template_unreadable':
        inputs['planning_scene'] = broken / 'template.yaml'
        inputs['planning_scene'].write_text('frame_id: [panda_link0\ncollision_objects: {\n',
                                            encoding='utf-8')
    elif case == 'template_without_phantom':
        inputs['planning_scene'] = write_template('template.yaml', {
            **template, 'collision_objects': [
                entry for entry in template['collision_objects'] if entry['id'] != 'phantom']})
    elif case == 'template_with_other_frame':
        inputs['planning_scene'] = write_template(
            'template.yaml', {**template, 'frame_id': 'some_other_frame'})
    elif case == 'missing_scene':
        inputs['scene'] = broken / 'does_not_exist.xml'
    elif case == 'scene_without_include':
        inputs['scene'] = broken / 'scene.xml'
        inputs['scene'].write_text(
            '<mujoco><worldbody><geom name="floor" type="plane" size="0 0 0.05"/></worldbody>'
            '</mujoco>', encoding='utf-8')
    elif case == 'missing_panda_model':
        inputs['panda_model'] = broken / 'does_not_exist.xml'
    elif case == 'no_panda_link0':
        inputs['panda_model'] = broken / 'panda.xml'
        inputs['panda_model'].write_text(
            '<mujoco><worldbody><body name="other"/></worldbody></mujoco>', encoding='utf-8')
    elif case == 'panda_link0_not_in_worldbody':
        inputs['panda_model'] = broken / 'panda.xml'
        inputs['panda_model'].write_text(
            '<mujoco><worldbody><body name="holder"><body name="panda_link0"/></body>'
            '</worldbody></mujoco>', encoding='utf-8')

    exit_code = run_generator(output_directory, **inputs)
    assert exit_code == 1
    assert 'error' in capsys.readouterr().err
    # Nothing is written: neither the MuJoCo scenes nor the MoveIt meshes and planning scenes.
    for directory in (output_directory, moveit_scene_directory_for(output_directory)):
        assert not directory.exists() or list(directory.iterdir()) == []
