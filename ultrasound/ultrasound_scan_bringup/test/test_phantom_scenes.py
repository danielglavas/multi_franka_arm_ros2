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
Tests of the MuJoCo phantom scenes and their generator (P3-T1).

The installed scenes scene_phantom_<shape>.xml are loaded with MuJoCo itself (Python package
3.2.x). The main test, "same place", shows that the phantom in MuJoCo and the point cloud of the
node are the same surface: for noise-free cloud points a ray is cast straight down with MuJoCo's
own ray function, starting 2 mm above the point, and it must hit the phantom after 2 mm. The
formulas of the generator script and of synthetic_surfaces.py are written separately, so this
really compares them.

Poses are converted with the pose MuJoCo itself computes for the body panda_link0, which is turned
180 degrees about z against the MuJoCo world.
"""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from ultrasound_scan_planning.synthetic_surface_publisher import DEFAULT_PARAMETERS
from ultrasound_scan_planning.synthetic_surfaces import (
    sample_surface, SHAPES, SurfaceSettings)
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
SYNTHETIC_SURFACE_YAML = BRINGUP_SHARE / 'config' / 'synthetic_surface.yaml'
PLANNING_SCENE_YAML = BRINGUP_SHARE / 'config' / 'planning_scene.yaml'
GENERATOR_SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / \
    'generate_phantom_scenes.py'

RAY_START_HEIGHT_M = 0.002          # rays start this far above the cloud point
RAY_DISTANCE_TOLERANCE_M = 0.00005  # 0.05 mm
EDGE_MARGIN_M = 0.001               # cloud points nearer than 1 mm to the footprint edge: skipped
RAY_TEST_SPACING_M = 0.004          # spacing of the cloud for the ray test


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
    config = tmp_path / 'synthetic_surface_ridge_y.yaml'
    config.write_text(yaml.safe_dump(
        {'synthetic_surface_publisher': {'ros__parameters': parameters}}), encoding='utf-8')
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


def run_generator(output_directory, config=SYNTHETIC_SURFACE_YAML, scene=PROBE_SCENE,
                  panda_model=PROBE_PANDA_MODEL):
    """Run the generator's main with the given inputs and return its exit code."""
    return load_generator_module().main([
        '--config', str(config), '--scene', str(scene), '--panda-model', str(panda_model),
        '--output-dir', str(output_directory)])


def test_installed_scenes_are_current(tmp_path):
    """A fresh run of the generator on the installed inputs reproduces the installed scenes."""
    assert run_generator(tmp_path) == 0
    for shape in SHAPES:
        file_name = f'scene_phantom_{shape}.xml'
        assert (tmp_path / file_name).read_bytes() == scene_path(shape).read_bytes(), \
            f'{file_name} is out of date, rebuild the package'


def test_generated_header_names_files_only():
    """The first line says the file is generated and names files, not folders."""
    first_line = scene_path('plane').read_text(encoding='utf-8').splitlines()[0]
    assert first_line == ('<!-- generated by generate_phantom_scenes.py from scene_probe.xml, '
                          'panda_probe.xml and synthetic_surface.yaml, do not edit -->')


@pytest.mark.parametrize('case', [
    'missing_config', 'missing_key', 'missing_scene', 'scene_without_include',
    'missing_panda_model', 'no_panda_link0', 'panda_link0_not_in_worldbody',
    'arch_radius_too_small'])
def test_generator_error_cases_return_one_and_write_nothing(tmp_path, capsys, case):
    """Each bad input gives exit code 1, a message on stderr, and no output file."""
    inputs = {'config': SYNTHETIC_SURFACE_YAML, 'scene': PROBE_SCENE,
              'panda_model': PROBE_PANDA_MODEL}
    parameters = read_yaml_parameters(SYNTHETIC_SURFACE_YAML)
    broken = tmp_path / 'broken_inputs'
    broken.mkdir()
    output_directory = tmp_path / 'output'

    def write_yaml(file_name, changed_parameters):
        """Write a YAML with the given parameters and return its path."""
        path = broken / file_name
        path.write_text(yaml.safe_dump(
            {'synthetic_surface_publisher': {'ros__parameters': changed_parameters}}),
            encoding='utf-8')
        return path

    if case == 'missing_config':
        inputs['config'] = broken / 'does_not_exist.yaml'
    elif case == 'missing_key':
        inputs['config'] = write_yaml('config.yaml', {
            key: value for key, value in parameters.items() if key != 'cylinder_radius_m'})
    elif case == 'arch_radius_too_small':
        inputs['config'] = write_yaml('config.yaml', {**parameters, 'arch_radius_m': 0.05})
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
    assert not output_directory.exists() or list(output_directory.iterdir()) == []
