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
Tests of the MuJoCo model with the placeholder probe (P1-T3).

The installed model scene_probe.xml is loaded with MuJoCo itself (Python package 3.2.x) and
compared with the processed URDF at the sim start pose, and with Franka's own scene_ng.xml.
Every pose is taken relative to panda_link0, because that body is turned by 180 degrees about z
against the MuJoCo world.
"""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from test_probe_description import (
    GEOMETRY_YAML, load_geometry, origin_to_matrix, parse_urdf, rotation_z)

try:
    import mujoco
    MUJOCO_IMPORT_ERROR = None
except ImportError as import_error:
    mujoco = None
    MUJOCO_IMPORT_ERROR = import_error

INSTALL_HINT = ('MuJoCo Python package missing. '
                'Install with: python3 -m pip install --user mujoco==3.2.0')

PACKAGE_NAME = 'ultrasound_probe_description'
SHARE_DIRECTORY = Path(get_package_share_directory(PACKAGE_NAME))
PROBE_MODEL_DIRECTORY = SHARE_DIRECTORY / 'mujoco'
PROBE_SCENE = PROBE_MODEL_DIRECTORY / 'scene_probe.xml'
PROBE_PANDA_MODEL = PROBE_MODEL_DIRECTORY / 'panda_probe.xml'
FRANKA_MUJOCO_DIRECTORY = Path(get_package_share_directory('franka_description')) / \
    'mujoco' / 'franka'
ARM_XACRO = Path(get_package_share_directory('franka_description')) / 'robots' / 'sim' / \
    'panda_arm_sim.urdf.xacro'
GENERATOR_SCRIPT = Path(__file__).resolve().parent.parent / 'scripts' / 'generate_mujoco_model.py'

PROBE_BODIES = ('probe_mount', 'probe_tip', 'camera_link')


# ----------------------------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------------------------

@pytest.fixture(autouse=True)
def require_mujoco_package():
    """Fail every test with the install command if the MuJoCo Python package is missing."""
    if mujoco is None:
        pytest.fail(f'{INSTALL_HINT} ({MUJOCO_IMPORT_ERROR})', pytrace=False)


def load_generator_module():
    """Import scripts/generate_mujoco_model.py from the source tree."""
    specification = importlib.util.spec_from_file_location('generate_mujoco_model',
                                                           GENERATOR_SCRIPT)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def urdf_transform(urdf_root, ancestor_link, descendant_link, joint_positions):
    """
    Return the 4x4 pose of descendant_link in ancestor_link, over fixed and revolute joints.

    A fixed joint contributes its origin transform. A revolute joint about its local z axis
    contributes origin * Rz(q), with q taken from joint_positions (0 if the joint is not listed).
    """
    joint_of_child = {}
    for joint in urdf_root.findall('joint'):
        joint_of_child[joint.find('child').get('link')] = joint
    transform = np.eye(4)
    link = descendant_link
    while link != ancestor_link:
        joint = joint_of_child[link]
        joint_transform = origin_to_matrix(joint.find('origin'))
        if joint.get('type') == 'revolute':
            axis = [float(value) for value in joint.find('axis').get('xyz').split()]
            assert axis == [0.0, 0.0, 1.0], f"{joint.get('name')} is not about local z"
            joint_transform = joint_transform @ np.block(
                [[rotation_z(joint_positions.get(joint.get('name'), 0.0)), np.zeros((3, 1))],
                 [np.zeros((1, 3)), np.ones((1, 1))]])
        else:
            assert joint.get('type') == 'fixed', joint.get('name')
        transform = joint_transform @ transform
        link = joint.find('parent').get('link')
    return transform


def relative_pose(position, rotation, reference_position, reference_rotation):
    """Return (position, rotation) of a pose expressed in the reference pose's frame."""
    return (reference_rotation.T @ (position - reference_position),
            reference_rotation.T @ rotation)


def body_pose(model, data, body_name):
    """Return (position (3,), rotation (3, 3)) of a body in the MuJoCo world."""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    return data.xpos[body_id].copy(), data.xmat[body_id].reshape(3, 3).copy()


def site_pose(model, data, site_name):
    """Return (position (3,), rotation (3, 3)) of a site in the MuJoCo world."""
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    return data.site_xpos[site_id].copy(), data.site_xmat[site_id].reshape(3, 3).copy()


def name_of(model, object_type, object_id):
    """Return the name of a MuJoCo object (empty string if unnamed)."""
    return mujoco.mj_id2name(model, object_type, object_id) or ''


def describe_geom(model, geom_id):
    """Return 'geom name (body name)' of a geom, for readable failure messages."""
    body_id = model.geom_bodyid[geom_id]
    geom_name = name_of(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or f'unnamed geom {geom_id}'
    return f'{geom_name} ({name_of(model, mujoco.mjtObj.mjOBJ_BODY, body_id)})'


def urdf_pose_in(urdf_root, reference_link, link, joint_positions):
    """Return (position, rotation) of a URDF link in the reference link at the given joints."""
    transform = urdf_transform(urdf_root, reference_link, link, joint_positions)
    return transform[:3, 3], transform[:3, :3]


@pytest.fixture(scope='module')
def probe_model():
    """Return the installed scene_probe.xml, compiled by MuJoCo."""
    return mujoco.MjModel.from_xml_path(str(PROBE_SCENE))


@pytest.fixture(scope='module')
def franka_model():
    """Return Franka's installed scene_ng.xml (no probe), compiled by MuJoCo."""
    return mujoco.MjModel.from_xml_path(str(FRANKA_MUJOCO_DIRECTORY / 'scene_ng.xml'))


def read_start_positions(urdf_root):
    """
    Return {joint name: position} of panda_joint1 to panda_joint7 at the sim start pose.

    Franka's panda_arm_sim.ros2_control.xacro writes each value of initial_positions as the
    param initial_position of its joint inside <ros2_control>, so the tests follow the xacro.
    """
    positions = {}
    for ros2_control in urdf_root.iter('ros2_control'):
        for joint in ros2_control.findall('joint'):
            for param in joint.findall('param'):
                if param.get('name') == 'initial_position':
                    positions[joint.get('name')] = float(param.text)
    expected_names = [f'panda_joint{index}' for index in range(1, 8)]
    assert sorted(positions) == sorted(expected_names), positions
    return positions


@pytest.fixture(scope='module')
def start_positions(urdf_root):
    """Return the start pose of the processed URDF, {joint name: position in rad}."""
    return read_start_positions(urdf_root)


@pytest.fixture(scope='module')
def probe_data_at_start_pose(probe_model, start_positions):
    """Return the data of the probe model with the sim start pose set and mj_forward run."""
    data = mujoco.MjData(probe_model)
    for joint_name, value in start_positions.items():
        joint_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        data.qpos[probe_model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(probe_model, data)
    return data


@pytest.fixture(scope='module')
def urdf_root():
    """Return the processed URDF with the probe, as an ElementTree root."""
    return parse_urdf(True)


def urdf_inertial(urdf_root, link_name):
    """Return (mass, inertial origin (3,), inertia matrix (3, 3)) of a URDF link."""
    for link in urdf_root.findall('link'):
        if link.get('name') == link_name:
            inertial = link.find('inertial')
            values = inertial.find('inertia')
            inertia = np.array([
                [float(values.get(key)) for key in ('ixx', 'ixy', 'ixz')],
                [float(values.get(key)) for key in ('ixy', 'iyy', 'iyz')],
                [float(values.get(key)) for key in ('ixz', 'iyz', 'izz')],
            ])
            origin = [float(value) for value in inertial.find('origin').get('xyz').split()]
            return float(inertial.find('mass').get('value')), np.array(origin), inertia
    raise AssertionError(f'URDF has no link {link_name}')


def urdf_collision_box(urdf_root, link_name):
    """Return (box size (3,), box origin xyz (3,)) of the one collision element of a URDF link."""
    for link in urdf_root.findall('link'):
        if link.get('name') == link_name:
            collisions = link.findall('collision')
            assert len(collisions) == 1
            size = [float(value) for value in collisions[0].find('geometry/box').get(
                'size').split()]
            origin = [float(value) for value in collisions[0].find('origin').get(
                'xyz').split()]
            return np.array(size), np.array(origin)
    raise AssertionError(f'URDF has no link {link_name}')


# ----------------------------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------------------------

def test_mujoco_package_version():
    """Test 1: the MuJoCo Python package is 3.2.x, the version of the C library in use."""
    assert mujoco.__version__.startswith('3.2.'), (
        f'MuJoCo {mujoco.__version__} found, 3.2.x needed. '
        'Install with: python3 -m pip install --user mujoco==3.2.0')


def test_model_loads_with_three_more_bodies(probe_model, franka_model):
    """Test 2: scene_probe.xml loads, with 3 more bodies and the same joints and actuators."""
    assert probe_model.nbody == franka_model.nbody + 3
    assert probe_model.njnt == franka_model.njnt
    assert probe_model.nu == franka_model.nu


def test_franka_names_are_kept(probe_model, franka_model):
    """Test 3: every body, joint, site and actuator of Franka's model exists, sites moved right."""
    object_types = (
        (mujoco.mjtObj.mjOBJ_BODY, franka_model.nbody),
        (mujoco.mjtObj.mjOBJ_JOINT, franka_model.njnt),
        (mujoco.mjtObj.mjOBJ_SITE, franka_model.nsite),
        (mujoco.mjtObj.mjOBJ_ACTUATOR, franka_model.nu),
    )
    for object_type, count in object_types:
        for object_id in range(count):
            name = name_of(franka_model, object_type, object_id)
            if name:
                assert mujoco.mj_name2id(probe_model, object_type, name) >= 0, \
                    f'{name} is missing in the probe model'

    def body_name_of_site(site_name):
        site_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_SITE, site_name)
        return name_of(probe_model, mujoco.mjtObj.mjOBJ_BODY, probe_model.site_bodyid[site_id])

    assert body_name_of_site('panda_flange_site') == 'panda_link8'
    assert body_name_of_site('panda_ee_site') == 'probe_tip'


def test_frames_match_the_urdf(probe_model, probe_data_at_start_pose, urdf_root, start_positions):
    """Test 4: probe_mount, probe_tip, camera_link and panda_ee_site equal the URDF poses."""
    data = probe_data_at_start_pose
    link0_position, link0_rotation = body_pose(probe_model, data, 'panda_link0')
    link8_position, link8_rotation = body_pose(probe_model, data, 'panda_link8')
    for name in PROBE_BODIES:
        position, rotation = body_pose(probe_model, data, name)

        # In panda_link0 at the start pose.
        mujoco_position, mujoco_rotation = relative_pose(
            position, rotation, link0_position, link0_rotation)
        urdf_position, urdf_rotation = urdf_pose_in(
            urdf_root, 'panda_link0', name, start_positions)
        assert mujoco_position == pytest.approx(urdf_position, abs=1e-6), name
        assert np.max(np.abs(mujoco_rotation - urdf_rotation)) < 1e-6, name

        # In panda_link8, which does not depend on the joint positions.
        mujoco_position, mujoco_rotation = relative_pose(
            position, rotation, link8_position, link8_rotation)
        urdf_position, urdf_rotation = urdf_pose_in(urdf_root, 'panda_link8', name, {})
        assert mujoco_position == pytest.approx(urdf_position, abs=1e-9), name
        assert np.max(np.abs(mujoco_rotation - urdf_rotation)) < 1e-9, name

    # The end effector site sits at the probe tip.
    site_position, site_rotation = site_pose(probe_model, data, 'panda_ee_site')
    mujoco_position, mujoco_rotation = relative_pose(
        site_position, site_rotation, link0_position, link0_rotation)
    urdf_position, urdf_rotation = urdf_pose_in(
        urdf_root, 'panda_link0', 'probe_tip', start_positions)
    assert mujoco_position == pytest.approx(urdf_position, abs=1e-6)
    assert np.max(np.abs(mujoco_rotation - urdf_rotation)) < 1e-6


def test_mass_and_inertia_match_urdf_and_yaml(probe_model, urdf_root):
    """Test 5: mass, inertial origin, full inertia matrix, subtree mass and gravcomp."""
    geometry = load_geometry()
    yaml_masses = {'probe_mount': geometry['mount']['mass_kg'],
                   'probe_tip': geometry['probe']['mass_kg'],
                   'camera_link': geometry['camera']['mass_kg']}
    urdf_mass_sum = 0.0
    for name in PROBE_BODIES:
        body_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_BODY, name)
        urdf_mass, urdf_origin, urdf_inertia = urdf_inertial(urdf_root, name)
        urdf_mass_sum += urdf_mass
        assert probe_model.body_mass[body_id] == pytest.approx(urdf_mass, abs=1e-12)
        assert probe_model.body_mass[body_id] == pytest.approx(yaml_masses[name], abs=1e-12)
        assert probe_model.body_ipos[body_id] == pytest.approx(urdf_origin, abs=1e-9)
        # The inertia matrix in the body frame is R diag(I) R^T, with R from body_iquat.
        inertia_rotation = np.zeros(9)
        mujoco.mju_quat2Mat(inertia_rotation, probe_model.body_iquat[body_id])
        inertia_rotation = inertia_rotation.reshape(3, 3)
        mujoco_inertia = inertia_rotation @ np.diag(
            probe_model.body_inertia[body_id]) @ inertia_rotation.T
        assert mujoco_inertia == pytest.approx(urdf_inertia, abs=1e-12), name
        assert probe_model.body_gravcomp[body_id] == 1.0, name

    mount_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_BODY, 'probe_mount')
    assert probe_model.body_subtreemass[mount_id] == pytest.approx(urdf_mass_sum, abs=1e-12)
    assert probe_model.body_subtreemass[mount_id] == pytest.approx(1.0, abs=0.01)


def test_collision_boxes_match_and_do_not_touch_at_start(
        probe_model, probe_data_at_start_pose, urdf_root):
    """Test 6: collision boxes equal the URDF ones, and nothing of the probe touches at start."""
    probe_body_ids = set()
    for name in PROBE_BODIES:
        body_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_BODY, name)
        probe_body_ids.add(body_id)
        collision_geoms = [geom_id for geom_id in range(probe_model.ngeom)
                           if probe_model.geom_bodyid[geom_id] == body_id
                           and probe_model.geom_group[geom_id] == 3]
        assert len(collision_geoms) == 1, name
        geom_id = collision_geoms[0]
        assert probe_model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_BOX, name
        urdf_size, urdf_origin = urdf_collision_box(urdf_root, name)
        # MuJoCo box sizes are half edge lengths.
        assert probe_model.geom_size[geom_id] * 2 == pytest.approx(urdf_size, abs=1e-12), name
        assert probe_model.geom_pos[geom_id] == pytest.approx(urdf_origin, abs=1e-12), name

    data = probe_data_at_start_pose
    touching_pairs = []
    for contact in data.contact[:data.ncon]:
        bodies = (probe_model.geom_bodyid[contact.geom1], probe_model.geom_bodyid[contact.geom2])
        if probe_body_ids & set(bodies):
            touching_pairs.append(tuple(describe_geom(probe_model, geom)
                                        for geom in (contact.geom1, contact.geom2)))
    assert not touching_pairs, f'probe geoms touch at the start pose: {touching_pairs}'


def test_wedge_mesh_vertices(probe_model):
    """Test 7: the wedge mesh has 8 vertices and the XML lists the corners from the YAML."""
    mesh_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_MESH, 'probe_mount_wedge')
    assert mesh_id >= 0
    assert probe_model.mesh_vertnum[mesh_id] == 8

    # MuJoCo recentres compiled mesh vertices, so the XML file is read, not model.mesh_vert.
    root = ElementTree.parse(PROBE_PANDA_MODEL).getroot()
    wedge = [mesh for mesh in root.iter('mesh') if mesh.get('name') == 'probe_mount_wedge']
    assert len(wedge) == 1
    xml_vertices = np.array([float(value) for value in wedge[0].get('vertex').split()]).reshape(
        -1, 3)
    expected = load_generator_module().wedge_vertices(load_geometry())
    assert xml_vertices.shape == (8, 3)
    assert xml_vertices == pytest.approx(expected, abs=1e-12)


def test_generator_rejects_bad_input(tmp_path, capsys):
    """Test 8: gripper model, model with a probe, no panda_link8, bad scene raise ValueError."""
    generator = load_generator_module()
    config = generator.mesh_generator.load_config(GEOMETRY_YAML)

    def parse(path):
        return ElementTree.parse(path).getroot()

    # panda.xml has the Franka hand on panda_link8.
    with pytest.raises(ValueError, match='already carries an end effector'):
        generator.add_probe_to_panda_model(
            parse(FRANKA_MUJOCO_DIRECTORY / 'panda.xml'), config, FRANKA_MUJOCO_DIRECTORY)

    # The generated model already holds probe_mount.
    with pytest.raises(ValueError, match='already carries an end effector'):
        generator.add_probe_to_panda_model(parse(PROBE_PANDA_MODEL), config, PROBE_MODEL_DIRECTORY)

    # A model without the body panda_link8 (the body is renamed in a copy).
    renamed_root = parse(FRANKA_MUJOCO_DIRECTORY / 'panda_ng.xml')
    for body in renamed_root.iter('body'):
        if body.get('name') == 'panda_link8':
            body.set('name', 'some_other_link')
    with pytest.raises(ValueError, match='no body panda_link8'):
        generator.add_probe_to_panda_model(renamed_root, config, FRANKA_MUJOCO_DIRECTORY)

    # A scene that includes panda.xml instead of panda_ng.xml.
    with pytest.raises(ValueError, match='panda_ng.xml'):
        generator.scene_with_probe(parse(FRANKA_MUJOCO_DIRECTORY / 'scene.xml'))

    # apply_joint_limits: no limits at all, and a model without panda_joint7.
    with pytest.raises(ValueError, match='panda_joint1'):
        generator.apply_joint_limits(parse(FRANKA_MUJOCO_DIRECTORY / 'panda_ng.xml'), {})
    full_limits = {f'panda_joint{index}': (-1.0, 1.0) for index in range(1, 8)}
    no_joint7_root = parse(FRANKA_MUJOCO_DIRECTORY / 'panda_ng.xml')
    for joint in no_joint7_root.iter('joint'):
        if joint.get('name') == 'panda_joint7':
            joint.set('name', 'some_other_joint')
    with pytest.raises(ValueError, match='panda_joint7'):
        generator.apply_joint_limits(no_joint7_root, full_limits)

    # apply_joint_dynamics_corrections: a model without panda_joint7.
    with pytest.raises(ValueError, match='panda_joint7'):
        generator.apply_joint_dynamics_corrections(
            no_joint7_root, generator.JOINT_DYNAMICS_CORRECTIONS)

    # The command line returns 1 and prints one line, and writes nothing.
    output_directory = tmp_path / 'rejected'
    exit_code = generator.main([
        '--panda-model', str(FRANKA_MUJOCO_DIRECTORY / 'panda.xml'),
        '--scene', str(FRANKA_MUJOCO_DIRECTORY / 'scene_ng.xml'),
        '--config', str(GEOMETRY_YAML),
        '--arm-xacro', str(ARM_XACRO),
        '--output-dir', str(output_directory)])
    assert exit_code == 1
    assert 'already carries an end effector' in capsys.readouterr().err
    assert not output_directory.exists()


def test_installed_model_is_current(tmp_path):
    """Test 9: the generator on the installed inputs reproduces the installed model files."""
    generator = load_generator_module()
    exit_code = generator.main([
        '--panda-model', str(FRANKA_MUJOCO_DIRECTORY / 'panda_ng.xml'),
        '--scene', str(FRANKA_MUJOCO_DIRECTORY / 'scene_ng.xml'),
        '--config', str(GEOMETRY_YAML),
        '--arm-xacro', str(ARM_XACRO),
        '--output-dir', str(tmp_path)])
    assert exit_code == 0
    for file_name in ('panda_probe.xml', 'scene_probe.xml'):
        assert (tmp_path / file_name).read_bytes() == \
            (PROBE_MODEL_DIRECTORY / file_name).read_bytes(), \
            f'{file_name} is out of date, rebuild the package'


def test_joint_limits_are_the_pandas(probe_model, urdf_root):
    """Test 10: the seven arm joints are limited, with the range of the Panda URDF."""
    urdf_limits = {}
    for joint in urdf_root.findall('joint'):
        limit = joint.find('limit')
        if joint.get('type') == 'revolute' and limit is not None:
            urdf_limits[joint.get('name')] = (float(limit.get('lower')), float(limit.get('upper')))
    for index in range(1, 8):
        name = f'panda_joint{index}'
        joint_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_JOINT, name)
        assert joint_id >= 0, name
        assert probe_model.jnt_limited[joint_id], name
        assert probe_model.jnt_range[joint_id] == pytest.approx(urdf_limits[name], abs=1e-12), name
    # Franka's FR3 range of joint 6 starts at 0.5445. The Panda's starts below zero.
    joint6_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_JOINT, 'panda_joint6')
    assert probe_model.jnt_range[joint6_id][0] < 0.0


# Gaz et al. 2019, "Dynamic Identification of the Franka Emika Panda Robot With Retrieval of
# Feasible Parameters Using Penalty-Based Optimization", IEEE RA-L 4(4), DOI
# 10.1109/LRA.2019.2931248, Supplementary material (revised October 15th, 2019).
# Table III, column "pi CLS": viscous coefficient f_v (MuJoCo damping) and Coulomb coefficient
# f_c (MuJoCo frictionloss) of joints 1 to 7. Joint 6 f_v is the column "pi OSI" instead,
# 1.6128e-4, because the CLS value -0.0132 is negative and not physical.
GAZ_VISCOUS_FRICTION = (0.0665, 0.1987, 0.0399, 0.2257, 0.1023, 1.6128e-4, 0.0638)
GAZ_COULOMB_FRICTION = (0.2450, 0.1523, 0.1827, 0.3591, 0.2669, 0.1658, 0.2109)
# Table VIII, masses m1 to m7 in kg (the link masses of panda_link1 to panda_link7).
GAZ_LINK_MASSES = (4.970684, 0.646926, 3.228604, 3.587895, 1.225946, 1.666555, 7.35522e-01)


def test_joint_dynamics_match_gaz_et_al(probe_model):
    """Test 11: damping, frictionloss and link masses of the arm equal the paper's values."""
    for index in range(1, 8):
        joint_id = mujoco.mj_name2id(
            probe_model, mujoco.mjtObj.mjOBJ_JOINT, f'panda_joint{index}')
        dof_id = probe_model.jnt_dofadr[joint_id]
        assert probe_model.dof_damping[dof_id] == pytest.approx(
            GAZ_VISCOUS_FRICTION[index - 1], abs=1e-12), f'joint {index} damping'
        assert probe_model.dof_frictionloss[dof_id] == pytest.approx(
            GAZ_COULOMB_FRICTION[index - 1], abs=1e-12), f'joint {index} frictionloss'
        body_id = mujoco.mj_name2id(probe_model, mujoco.mjtObj.mjOBJ_BODY, f'panda_link{index}')
        assert probe_model.body_mass[body_id] == pytest.approx(
            GAZ_LINK_MASSES[index - 1], abs=1e-12), f'panda_link{index} mass'
        # Negative damping adds energy, so no arm joint may have it.
        assert probe_model.dof_damping[dof_id] >= 0.0, f'joint {index}'


def test_mount_direction_in_start_pose(probe_model, probe_data_at_start_pose):
    """
    Test 12: probe_mount +y is base +x at the start pose.

    The start pose (joint 7 = pi/4) and the mount yaw together make the camera side point
    away from the base.
    """
    _, link0_rotation = body_pose(probe_model, probe_data_at_start_pose, 'panda_link0')
    _, mount_rotation = body_pose(probe_model, probe_data_at_start_pose, 'probe_mount')
    mount_y_in_link0 = link0_rotation.T @ mount_rotation[:, 1]
    assert mount_y_in_link0 == pytest.approx([1.0, 0.0, 0.0], abs=1e-6)
