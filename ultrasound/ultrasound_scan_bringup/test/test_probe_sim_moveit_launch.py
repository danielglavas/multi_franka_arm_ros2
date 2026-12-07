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
from launch_ros.actions import Node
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
        for name_parts, value in parameter_dict.items():
            flat[''.join(part.text for part in name_parts)] = substitutions_to_python(value)
    return flat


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
        'robot_xacro', 'mujoco_scene', 'mujoco_server_launch', 'srdf_xacro', 'kinematics_config',
        'moveit_controllers_config', 'sim_controllers_config', 'ompl_planning_config',
        'rviz_config', 'planning_scene_config'}
    for key, path in paths.items():
        assert Path(path).is_file(), f'{key}: {path} is not a file'


def test_launch_arguments_and_defaults(description):
    """The four launch arguments exist with their default values; one MuJoCo include exists."""
    assert isinstance(description, LaunchDescription)
    arguments = {entity.name: entity for entity in description.entities
                 if isinstance(entity, DeclareLaunchArgument)}
    assert set(arguments) == {
        'use_rviz', 'unpause', 'load_multi_mode_controller', 'load_planning_scene'}
    defaults = {name: argument.default_value[0].perform(None)
                for name, argument in arguments.items()}
    assert defaults == {'use_rviz': 'true', 'unpause': 'false',
                        'load_multi_mode_controller': 'false', 'load_planning_scene': 'true'}
    includes = [e for e in description.entities if isinstance(e, IncludeLaunchDescription)]
    assert len(includes) == 1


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
    """One planning_scene_publisher node: conditional, sim time, scene file that exists."""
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
    scene_file = Path(parameters['scene_file'])
    assert scene_file.is_file(), f'scene_file {scene_file} does not exist'
    assert scene_file.as_posix().endswith('config/planning_scene.yaml')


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


def test_missing_yaml_file_names_its_path(launch_module, tmp_path):
    """A missing YAML file makes load_yaml_file fail with the file path in the message."""
    missing_path = str(tmp_path / 'does_not_exist.yaml')
    with pytest.raises(RuntimeError) as error:
        launch_module.load_yaml_file(missing_path)
    assert missing_path in str(error.value)
