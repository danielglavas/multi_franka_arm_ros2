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
Tests of probe_sim_moveit.launch.py (P2-T2).

The installed launch file is loaded from the share directory. Nothing is started: the tests only
check the launch description and the files it points to.
"""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import TextSubstitution
from launch.utilities import normalize_to_list_of_substitutions
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
import pytest
import yaml

LAUNCH_FILE = Path(get_package_share_directory('ultrasound_scan_bringup')) / 'launch' / \
    'probe_sim_moveit.launch.py'


def load_launch_module():
    """Import the installed probe_sim_moveit.launch.py as a module and return it."""
    spec = importlib.util.spec_from_file_location('probe_sim_moveit_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def substitutions_to_python(value):
    """
    Turn launch substitutions inside a node parameter value into plain Python values.

    A tuple or list of TextSubstitution becomes one string; a tuple of such lists becomes a list
    of strings; every other value (numbers, booleans, ParameterValue) is returned unchanged.
    """
    if isinstance(value, TextSubstitution):
        return value.text
    if isinstance(value, (tuple, list)):
        converted = [substitutions_to_python(item) for item in value]
        if value and all(isinstance(item, TextSubstitution) for item in value):
            # launch writes string values as YAML, which can add the end marker "\n...\n".
            return ''.join(converted).removesuffix('\n...\n')
        return converted
    return value


def flatten_node_parameters(node) -> dict:
    """
    Return all parameters of a Node as one dict with dotted names, like 'a.b.c': value.

    launch_ros stores the parameters of a Node already flattened, but with the name as a tuple of
    TextSubstitution (the dots are separate pieces). The tests have to read that private field,
    because the Node has no public way to get the parameters before it runs.
    """
    flat = {}
    for parameter_dict in node._Node__parameters:
        if not isinstance(parameter_dict, dict):
            continue  # a ParameterFile (a YAML file path), see node_parameter_file_paths
        for name_parts, value in parameter_dict.items():
            flat[''.join(part.text for part in name_parts)] = substitutions_to_python(value)
    return flat


def node_parameter_file_paths(node) -> list:
    """
    Return the paths of the YAML parameter files given to a Node, as strings.

    launch_ros turns a plain path in the parameters list into a ParameterFile object, which is
    kept apart from the parameter dictionaries that flatten_node_parameters reads.
    """
    paths = []
    for entry in node._Node__parameters:
        if isinstance(entry, ParameterFile):
            param_file = entry.param_file
            if isinstance(param_file, (list, tuple)):
                param_file = ''.join(part.text for part in param_file)
            paths.append(str(param_file))
    return paths


def find_nodes(description, package, executable):
    """Return the Node actions of a launch description with the given package and executable."""
    return [entity for entity in description.entities
            if isinstance(entity, Node) and entity.node_package == package
            and entity.node_executable == executable]


@pytest.fixture(scope='module')
def launch_module():
    """Return the loaded launch module, shared by all tests."""
    return load_launch_module()


@pytest.fixture(scope='module')
def description(launch_module):
    """Return the launch description built by the launch file."""
    return launch_module.generate_launch_description()


def test_file_paths_exist(launch_module):
    """Every file the launch file uses exists."""
    paths = launch_module.probe_sim_moveit_file_paths()
    assert set(paths) == {
        'robot_xacro', 'mujoco_scene_arched_block', 'mujoco_scene_plane', 'mujoco_scene_cylinder',
        'mujoco_scene_ellipsoid_cap', 'mujoco_server_launch', 'srdf_xacro', 'kinematics_config',
        'moveit_controllers_config', 'sim_controllers_config', 'ompl_planning_config',
        'rviz_config', 'planning_scene_arched_block', 'planning_scene_plane',
        'planning_scene_cylinder', 'planning_scene_ellipsoid_cap', 'scan_executor_config',
        'joint_limits_config', 'synthetic_surface_config'}
    for key, path in paths.items():
        assert Path(path).is_file(), f'{key}: {path} is not a file'


def test_launch_arguments_and_defaults(description):
    """The six launch arguments exist with their default values; one MuJoCo include exists."""
    assert isinstance(description, LaunchDescription)
    arguments = {entity.name: entity for entity in description.entities
                 if isinstance(entity, DeclareLaunchArgument)}
    assert set(arguments) == {
        'use_rviz', 'unpause', 'load_multi_mode_controller', 'load_planning_scene',
        'start_scan_executor', 'phantom_shape'}
    defaults = {name: argument.default_value[0].perform(None)
                for name, argument in arguments.items()}
    assert defaults == {'use_rviz': 'true', 'unpause': 'false',
                        'load_multi_mode_controller': 'false', 'load_planning_scene': 'true',
                        'start_scan_executor': 'true', 'phantom_shape': 'arched_block'}
    includes = [e for e in description.entities if isinstance(e, IncludeLaunchDescription)]
    assert len(includes) == 1


def test_phantom_shape_argument_default_and_choices(description):
    """phantom_shape offers the four shapes, and its default is the shape in the YAML."""
    arguments = {entity.name: entity for entity in description.entities
                 if isinstance(entity, DeclareLaunchArgument)}
    phantom_shape = arguments['phantom_shape']
    assert sorted(phantom_shape.choices) == ['arched_block', 'cylinder', 'ellipsoid_cap', 'plane']
    yaml_shape = load_synthetic_surface_parameters()['shape']
    assert phantom_shape.default_value[0].perform(None) == yaml_shape


def test_modelfile_follows_phantom_shape_and_exists(description):
    """The MuJoCo include's modelfile is scene_phantom_<shape>.xml, an existing file per shape."""
    include = next(e for e in description.entities if isinstance(e, IncludeLaunchDescription))
    # The launch file gives a list of strings and substitutions; normalise it to substitutions.
    modelfile = normalize_to_list_of_substitutions(dict(include.launch_arguments)['modelfile'])
    for shape in ('arched_block', 'plane', 'cylinder', 'ellipsoid_cap'):
        context = LaunchContext()
        context.launch_configurations['phantom_shape'] = shape
        resolved = ''.join(part.perform(context) for part in modelfile)
        assert Path(resolved).name == f'scene_phantom_{shape}.xml'
        assert Path(resolved).is_file(), f'{resolved} does not exist'


def test_spawners(description):
    """Three active spawners, and one inactive multi_mode_controller spawner with a condition."""
    spawners = find_nodes(description, 'controller_manager', 'spawner')
    assert len(spawners) == 4
    by_controller = {spawner._Node__arguments[0]: spawner for spawner in spawners}
    assert set(by_controller) == {
        'joint_state_broadcaster', 'franka_robot_state_broadcaster', 'panda_arm_controller',
        'multi_mode_controller'}
    for name in ('joint_state_broadcaster', 'franka_robot_state_broadcaster',
                 'panda_arm_controller'):
        assert '--inactive' not in by_controller[name]._Node__arguments
        assert by_controller[name].condition is None
        assert '/controller_manager' in by_controller[name]._Node__arguments

    multi_mode_spawner = by_controller['multi_mode_controller']
    assert '--inactive' in multi_mode_spawner._Node__arguments
    condition = multi_mode_spawner.condition
    assert isinstance(condition, IfCondition)
    # The condition must follow the launch argument load_multi_mode_controller.
    for argument_value, expected in (('true', True), ('false', False)):
        context = LaunchContext()
        context.launch_configurations['load_multi_mode_controller'] = argument_value
        assert condition.evaluate(context) is expected


def test_move_group_and_state_publisher_parameters(description):
    """move_group and robot_state_publisher use sim time; move_group has IK and OMPL entries."""
    state_publishers = find_nodes(description, 'robot_state_publisher', 'robot_state_publisher')
    assert len(state_publishers) == 1
    # The MuJoCo plugin reads robot_description from the node with exactly this name.
    assert state_publishers[0]._Node__node_name == 'robot_state_publisher'
    assert flatten_node_parameters(state_publishers[0])['use_sim_time'] is True

    move_groups = find_nodes(description, 'moveit_ros_move_group', 'move_group')
    assert len(move_groups) == 1
    parameters = flatten_node_parameters(move_groups[0])
    assert parameters['use_sim_time'] is True
    assert parameters['robot_description_kinematics.panda_probe.kinematics_solver']
    probe_planners = parameters['move_group.panda_probe.planner_configs']
    assert probe_planners, 'panda_probe has no OMPL planners'
    assert probe_planners == parameters['move_group.panda_arm.planner_configs']
    assert 'robot_description' in parameters and 'robot_description_semantic' in parameters
    assert parameters['moveit_controller_manager'] == \
        'moveit_simple_controller_manager/MoveItSimpleControllerManager'
    assert parameters['moveit_simple_controller_manager.panda_arm_controller.action_ns'] == \
        'follow_joint_trajectory'


def test_rviz_node_has_same_moveit_parameters_and_sim_time(description):
    """The optional RViz node uses sim time and the kinematics, OMPL and semantic parameters."""
    rviz_nodes = find_nodes(description, 'rviz2', 'rviz2')
    assert len(rviz_nodes) == 1
    assert isinstance(rviz_nodes[0].condition, IfCondition)
    parameters = flatten_node_parameters(rviz_nodes[0])
    assert parameters['use_sim_time'] is True
    assert parameters['robot_description_kinematics.panda_probe.kinematics_solver']
    assert parameters['move_group.panda_probe.planner_configs']
    assert 'robot_description_semantic' in parameters


def test_load_planning_scene_argument_defaults_to_true(description):
    """The launch argument load_planning_scene is declared and its default is true."""
    arguments = {entity.name: entity for entity in description.entities
                 if isinstance(entity, DeclareLaunchArgument)}
    assert 'load_planning_scene' in arguments
    assert arguments['load_planning_scene'].default_value[0].perform(None) == 'true'


def test_planning_scene_publisher_node(description):
    """One planning_scene_publisher node: conditional, sim time, a scene file per phantom shape."""
    publishers = find_nodes(description, 'ultrasound_scan_execution', 'planning_scene_publisher')
    assert len(publishers) == 1
    publisher = publishers[0]
    assert isinstance(publisher.condition, IfCondition)
    # The condition must follow the launch argument load_planning_scene.
    for argument_value, expected in (('true', True), ('false', False)):
        context = LaunchContext()
        context.launch_configurations['load_planning_scene'] = argument_value
        assert publisher.condition.evaluate(context) is expected
    parameters = flatten_node_parameters(publisher)
    assert parameters['use_sim_time'] is True
    # scene_file is a list of text and the launch argument phantom_shape, joined to one string:
    # <folder>/planning_scene_ + <shape> + .yaml. Resolve it for every shape.
    scene_file_parts = parameters['scene_file']
    for shape in ('arched_block', 'plane', 'cylinder', 'ellipsoid_cap'):
        context = LaunchContext()
        context.launch_configurations['phantom_shape'] = shape
        resolved = ''.join(part if isinstance(part, str) else part.perform(context)
                           for part in scene_file_parts)
        scene_file = Path(resolved)
        assert scene_file.name == f'planning_scene_{shape}.yaml'
        assert scene_file.is_file(), f'scene_file {scene_file} does not exist'
        assert scene_file.parent.name == 'planning_scenes'


def test_start_scan_executor_argument_defaults_to_true(description):
    """The launch argument start_scan_executor is declared and its default is true."""
    arguments = {entity.name: entity for entity in description.entities
                 if isinstance(entity, DeclareLaunchArgument)}
    assert 'start_scan_executor' in arguments
    assert arguments['start_scan_executor'].default_value[0].perform(None) == 'true'


def test_scan_path_executor_node(description, launch_module):
    """One scan_path_executor node: conditional, sim time, MoveIt parameters, its YAML file."""
    executors = find_nodes(description, 'ultrasound_scan_execution', 'scan_path_executor')
    assert len(executors) == 1
    executor = executors[0]
    assert executor._Node__node_name == 'scan_path_executor'
    assert isinstance(executor.condition, IfCondition)
    # The condition must follow the launch argument start_scan_executor.
    for argument_value, expected in (('true', True), ('false', False)):
        context = LaunchContext()
        context.launch_configurations['start_scan_executor'] = argument_value
        assert executor.condition.evaluate(context) is expected
    parameters = flatten_node_parameters(executor)
    assert parameters['use_sim_time'] is True
    # MoveGroupInterface inside the node reads these three from the node's own parameters.
    assert 'robot_description' in parameters
    assert 'robot_description_semantic' in parameters
    assert parameters['robot_description_kinematics.panda_probe.kinematics_solver']
    # The parameter file is the installed config/scan_path_executor.yaml and it exists.
    expected_path = launch_module.probe_sim_moveit_file_paths()['scan_executor_config']
    assert node_parameter_file_paths(executor) == [expected_path]
    assert Path(expected_path).is_file()
    assert Path(expected_path).as_posix().endswith('config/scan_path_executor.yaml')


def test_joint_acceleration_limits_on_all_three_nodes(description):
    """move_group, scan_path_executor and rviz2 get the acceleration limits, no velocity flag."""
    nodes = (find_nodes(description, 'moveit_ros_move_group', 'move_group')
             + find_nodes(description, 'ultrasound_scan_execution', 'scan_path_executor')
             + find_nodes(description, 'rviz2', 'rviz2'))
    assert len(nodes) == 3
    prefix = 'robot_description_planning.joint_limits.'
    for node in nodes:
        parameters = flatten_node_parameters(node)
        assert parameters[prefix + 'panda_joint2.max_acceleration'] == 1.875
        assert parameters[prefix + 'panda_joint7.max_acceleration'] == 5.0
        assert parameters[prefix + 'panda_joint1.has_acceleration_limits'] is True
        # An explicit has_velocity_limits would switch the URDF velocity limit on or off.
        velocity_flags = [name for name in parameters
                          if name.startswith(prefix) and name.endswith('has_velocity_limits')]
        assert velocity_flags == []


def test_rviz_config_motion_planning_display(launch_module):
    """The RViz config enables the MotionPlanning display with planning group panda_probe."""
    rviz_path = launch_module.probe_sim_moveit_file_paths()['rviz_config']
    with open(rviz_path, encoding='utf-8') as rviz_file:
        rviz_config = yaml.safe_load(rviz_file)
    displays = rviz_config['Visualization Manager']['Displays']
    motion_planning = [display for display in displays
                       if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning']
    assert len(motion_planning) == 1
    assert motion_planning[0]['Enabled'] is True
    assert motion_planning[0]['Planning Request']['Planning Group'] == 'panda_probe'


def load_synthetic_surface_parameters() -> dict:
    """Return the parameters of the synthetic_surface_publisher node from its installed YAML."""
    yaml_path = Path(get_package_share_directory('ultrasound_scan_bringup')) / 'config' / \
        'synthetic_surface.yaml'
    with open(yaml_path, encoding='utf-8') as yaml_file:
        return yaml.safe_load(yaml_file)['synthetic_surface_publisher']['ros__parameters']


def test_synthetic_surface_publisher_node(description, launch_module):
    """One publisher node: the YAML first, then shape from phantom_shape, then sim time."""
    publishers = find_nodes(description, 'ultrasound_scan_planning', 'synthetic_surface_publisher')
    assert len(publishers) == 1
    publisher = publishers[0]
    assert publisher._Node__node_name == 'synthetic_surface_publisher'

    # The YAML file is the installed config/synthetic_surface.yaml and it exists.
    expected_path = launch_module.probe_sim_moveit_file_paths()['synthetic_surface_config']
    assert node_parameter_file_paths(publisher) == [expected_path]
    assert Path(expected_path).as_posix().endswith('config/synthetic_surface.yaml')

    # Later entries override earlier ones, so the order must be: YAML file, shape, sim time.
    entries = publisher._Node__parameters
    assert isinstance(entries[0], ParameterFile)
    assert isinstance(entries[1], dict) and isinstance(entries[2], dict)
    parameters = flatten_node_parameters(publisher)
    assert parameters['use_sim_time'] is True
    assert list(flatten_node_parameters_of_entry(entries[1])) == ['shape']
    assert list(flatten_node_parameters_of_entry(entries[2])) == ['use_sim_time']

    # `shape` is the launch argument phantom_shape: resolve it for two values.
    shape_value = parameters['shape']
    for shape in ('plane', 'cylinder'):
        context = LaunchContext()
        context.launch_configurations['phantom_shape'] = shape
        assert ''.join(part.perform(context) for part in shape_value) == shape


def flatten_node_parameters_of_entry(parameter_dict) -> dict:
    """Return one parameter dictionary of a Node with its names joined to plain strings."""
    return {''.join(part.text for part in name_parts): value
            for name_parts, value in parameter_dict.items()}


def test_rviz_config_surface_cloud_display_and_scene_alpha(launch_module):
    """The RViz config shows /scan/surface_cloud (Transient Local); the scene alpha is low."""
    rviz_path = launch_module.probe_sim_moveit_file_paths()['rviz_config']
    with open(rviz_path, encoding='utf-8') as rviz_file:
        rviz_config = yaml.safe_load(rviz_file)
    displays = rviz_config['Visualization Manager']['Displays']

    clouds = [display for display in displays
              if display.get('Class') == 'rviz_default_plugins/PointCloud2']
    assert [cloud['Name'] for cloud in clouds] == ['SurfaceCloud']
    cloud = clouds[0]
    assert cloud['Enabled'] is True
    assert cloud['Topic']['Value'] == '/scan/surface_cloud'
    assert cloud['Topic']['Durability Policy'] == 'Transient Local'
    assert cloud['Topic']['Reliability Policy'] == 'Reliable'
    assert cloud['Style'] == 'Flat Squares'
    # 4 mm squares: with 2 mm squares about 32 % of the clicks of Publish Point pass between them.
    assert cloud['Size (m)'] == pytest.approx(0.004, abs=1e-12)
    assert cloud['Color Transformer'] == 'FlatColor'
    assert cloud['Selectable'] is True

    # MoveIt's phantom box would hide the cloud at the old alpha 0.9, in both displays.
    scene_alphas = {display['Class']: display['Scene Geometry']['Scene Alpha']
                    for display in displays
                    if display.get('Class') in ('moveit_rviz_plugin/PlanningScene',
                                                'moveit_rviz_plugin/MotionPlanning')}
    assert set(scene_alphas) == {'moveit_rviz_plugin/PlanningScene',
                                 'moveit_rviz_plugin/MotionPlanning'}
    assert all(alpha <= 0.5 for alpha in scene_alphas.values()), scene_alphas


def test_missing_yaml_file_names_its_path(launch_module, tmp_path):
    """A missing YAML file makes load_yaml_file fail with the file path in the message."""
    missing_path = str(tmp_path / 'does_not_exist.yaml')
    with pytest.raises(RuntimeError) as error:
        launch_module.load_yaml_file(missing_path)
    assert missing_path in str(error.value)
