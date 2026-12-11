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
Launch file: MuJoCo simulation of the Panda with the placeholder probe, planned with MoveIt2.

SIMULATION ONLY. Nothing here can reach the real robot: only the MuJoCo hardware plugin is used.

It is self-contained: it does not include probe_sim.launch.py (which stays unchanged). It starts,
all on simulation time (use_sim_time true, MuJoCo publishes /clock):
  - the MuJoCo server (Franka's launch file, reused unchanged) with the probe scene plus a
    phantom of the shape given by phantom_shape (mujoco/scene_phantom_<shape>.xml, generated at
    build time) and our ros2_control configuration probe_moveit_sim_controllers.yaml,
  - synthetic_surface_publisher: stands in for the 3D camera and publishes one point cloud of the
    same shape on /scan/surface_cloud (frame panda_link0). Parameters come from
    config/synthetic_surface.yaml; the launch argument phantom_shape overrides its `shape`, so
    cloud and phantom always show the same shape. The cloud also shows in RViz (SurfaceCloud),
  - robot_state_publisher with the probe URDF,
  - the controller spawners: joint_state_broadcaster, franka_robot_state_broadcaster and
    panda_arm_controller (active), and with load_multi_mode_controller:=true also
    multi_mode_controller (inactive, so it can be switched on later by hand),
  - move_group (MoveIt2) with the planning group panda_probe, KDL inverse kinematics, the OMPL
    planners, the joint acceleration limits from config/probe_joint_limits.yaml, and execution
    through /panda_arm_controller/follow_joint_trajectory,
  - planning_scene_publisher (one-shot, with load_planning_scene:=true, the default): adds the
    table and phantom from planning_scenes/planning_scene_<shape>.yaml (generated at build time
    from the template config/planning_scene.yaml) to move_group's planning scene, then exits.
    MoveIt's phantom is a mesh of the shape given by phantom_shape, scaled by
    moveit_phantom_scale (0.95, in config/synthetic_surface.yaml), so the cloud lies on top of it.
    The node only changes the planning scene and never moves the robot,
  - scan_path_executor (with start_scan_executor:=true, the default): plans a path through the
    probe_tip poses on /scan/path_poses when /scan/plan is called, and moves the robot only when
    /scan/execute is called. Parameters come from config/scan_path_executor.yaml,
  - optionally RViz with the MotionPlanning display.

Left out compared with franka_moveit_config/launch/sim_moveit.launch.py:
  - the warehouse/mongodb server: nothing is stored in a database.
  - joint_state_publisher: it only merged the gripper joint states, and there is no gripper here.
  - the gripper controller and the gripper joint group: the Franka hand is not part of this robot.
  - Franka's standalone impedance controllers: the multi mode controller contains them.

Differences of rviz/probe_moveit.rviz from franka_moveit_config/rviz/moveit.rviz (RViz files
cannot hold comments): the MotionPlanning display is Enabled true, and its Planning Group is
panda_probe; a PointCloud2 display named SurfaceCloud shows /scan/surface_cloud (Reliable,
Transient Local, flat orange squares of 4 mm); and Scene Alpha is 0.3 instead of 0.9 in the
PlanningScene and MotionPlanning displays, so that MoveIt's phantom does not hide the cloud.
Nothing else changed. Why 4 mm squares: the cloud has points every 2 mm with 1 mm noise, and
RViz's Publish Point hits a point only if the click is on a square. With squares of 2 mm about a
third of the clicks (32 %, seen from above) pass between them and hit MoveIt's body below the
cloud; with squares of 4 mm it is 0.3 %.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

# Controllers that are started and made active by a spawner.
ACTIVE_CONTROLLERS = (
    'joint_state_broadcaster', 'franka_robot_state_broadcaster', 'panda_arm_controller')

# Planning group of the robot and the Franka group whose OMPL planner list it copies.
PROBE_PLANNING_GROUP = 'panda_probe'
FRANKA_PLANNING_GROUP = 'panda_arm'

# Shapes of the synthetic phantom. The same four names are in ultrasound_scan_planning
# (synthetic_surfaces.SHAPES) and in scripts/generate_phantom_scenes.py; a test checks that a
# generated scene file exists for each of them. The first one is the default (CIRS 057A top).
PHANTOM_SHAPES = ('arched_block', 'plane', 'cylinder', 'ellipsoid_cap')
DEFAULT_PHANTOM_SHAPE = 'arched_block'


def probe_sim_moveit_file_paths() -> dict:
    """Return the absolute paths of every file this launch file uses, by purpose."""
    probe_description_share = get_package_share_directory('ultrasound_probe_description')
    bringup_share = get_package_share_directory('ultrasound_scan_bringup')
    franka_bringup_share = get_package_share_directory('franka_bringup')
    franka_moveit_share = get_package_share_directory('franka_moveit_config')
    paths = {
        'robot_xacro': os.path.join(
            probe_description_share, 'urdf', 'panda_probe_sim.urdf.xacro'),
        'mujoco_server_launch': os.path.join(
            franka_bringup_share, 'launch', 'sim', 'launch_mujoco_ros_server.launch'),
        'srdf_xacro': os.path.join(bringup_share, 'srdf', 'panda_probe.srdf.xacro'),
        'kinematics_config': os.path.join(bringup_share, 'config', 'probe_kinematics.yaml'),
        'joint_limits_config': os.path.join(bringup_share, 'config', 'probe_joint_limits.yaml'),
        'moveit_controllers_config': os.path.join(
            bringup_share, 'config', 'probe_moveit_controllers.yaml'),
        'sim_controllers_config': os.path.join(
            bringup_share, 'config', 'probe_moveit_sim_controllers.yaml'),
        'ompl_planning_config': os.path.join(franka_moveit_share, 'config', 'ompl_planning.yaml'),
        'rviz_config': os.path.join(bringup_share, 'rviz', 'probe_moveit.rviz'),
        'scan_executor_config': os.path.join(bringup_share, 'config', 'scan_path_executor.yaml'),
        'synthetic_surface_config': os.path.join(
            bringup_share, 'config', 'synthetic_surface.yaml'),
    }
    # One MuJoCo scene per phantom shape: probe scene plus phantom (generated at build time).
    # One MoveIt planning scene per shape: the table and a mesh phantom (also generated).
    for shape in PHANTOM_SHAPES:
        paths[f'mujoco_scene_{shape}'] = os.path.join(
            bringup_share, 'mujoco', f'scene_phantom_{shape}.xml')
        paths[f'planning_scene_{shape}'] = os.path.join(
            bringup_share, 'planning_scenes', f'planning_scene_{shape}.yaml')
    return paths


def load_yaml_file(file_path: str) -> dict:
    """
    Read a YAML file and return its contents; a missing file raises an error naming the path.

    Franka's load_yaml returns None for a missing file, which hides the problem until MoveIt
    starts without its parameters. Here the launch fails at once instead.
    """
    try:
        with open(file_path, 'r', encoding='utf-8') as yaml_file:
            contents = yaml.safe_load(yaml_file)
    except OSError as error:
        raise RuntimeError(f'Cannot read the YAML file {file_path}: {error}') from error
    if not isinstance(contents, dict):
        raise RuntimeError(f'The YAML file {file_path} does not contain a mapping at top level.')
    return contents


def build_ompl_planning_parameters(ompl_planning_yaml: dict) -> dict:
    """
    Return the OMPL pipeline parameters for move_group, with an entry for panda_probe.

    The entry of the new group is built here (not in a YAML file) as a copy of the planner_configs
    list of Franka's panda_arm group, so both groups offer the same planners.
    """
    if FRANKA_PLANNING_GROUP not in ompl_planning_yaml:
        raise RuntimeError(
            f'The OMPL planning YAML has no "{FRANKA_PLANNING_GROUP}" entry to copy the planner '
            f'list from (keys: {sorted(ompl_planning_yaml)}).')
    ompl_planning_yaml = dict(ompl_planning_yaml)
    ompl_planning_yaml[PROBE_PLANNING_GROUP] = {
        'planner_configs': list(ompl_planning_yaml[FRANKA_PLANNING_GROUP]['planner_configs'])}
    # Same plugin, request adapters and bounds tolerance as Franka's sim_moveit.launch.py.
    return {
        'move_group': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                                'default_planner_request_adapters/ResolveConstraintFrames '
                                'default_planner_request_adapters/FixWorkspaceBounds '
                                'default_planner_request_adapters/FixStartStateBounds '
                                'default_planner_request_adapters/FixStartStateCollision '
                                'default_planner_request_adapters/FixStartStatePathConstraints',
            'start_state_max_bounds_error': 0.1,
            **ompl_planning_yaml,
        }
    }


def generate_launch_description() -> LaunchDescription:
    """Build the launch description: arguments, MuJoCo, state publisher, spawners, MoveIt, RViz."""
    paths = probe_sim_moveit_file_paths()

    # Launch arguments. MuJoCo starts paused by default, like the other sim launch files.
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Start RViz with the MotionPlanning display.')
    declare_unpause = DeclareLaunchArgument(
        'unpause', default_value='false',
        description='Start the MuJoCo simulation running instead of paused.')
    declare_load_planning_scene = DeclareLaunchArgument(
        'load_planning_scene', default_value='true',
        description='Add the table and the phantom (a mesh of the shape phantom_shape, scaled by '
                    'moveit_phantom_scale) from planning_scenes/planning_scene_<shape>.yaml to '
                    "MoveIt's planning scene.")
    declare_load_multi_mode_controller = DeclareLaunchArgument(
        'load_multi_mode_controller', default_value='false',
        description='Also load multi_mode_controller (inactive), for switching to impedance '
                    'control by hand.')
    declare_start_scan_executor = DeclareLaunchArgument(
        'start_scan_executor', default_value='true',
        description='Start the scan_path_executor node. It moves nothing until /scan/execute '
                    'is called.')
    declare_phantom_shape = DeclareLaunchArgument(
        'phantom_shape', default_value=DEFAULT_PHANTOM_SHAPE, choices=list(PHANTOM_SHAPES),
        description='Shape of the synthetic phantom: MuJoCo shows it, the point cloud on '
                    "/scan/surface_cloud follows it, and MoveIt's phantom has this shape "
                    '(scaled to moveit_phantom_scale).')

    # Read all YAML files now: a missing file stops the launch here with its path in the message.
    kinematics_yaml = load_yaml_file(paths['kinematics_config'])
    joint_limits_yaml = load_yaml_file(paths['joint_limits_config'])
    moveit_controllers_yaml = load_yaml_file(paths['moveit_controllers_config'])
    ompl_planning_yaml = load_yaml_file(paths['ompl_planning_config'])
    load_yaml_file(paths['sim_controllers_config'])  # only checked here, MuJoCo reads it itself
    for shape in PHANTOM_SHAPES:  # only checked here, the node reads the chosen one itself
        load_yaml_file(paths[f'planning_scene_{shape}'])
    load_yaml_file(paths['scan_executor_config'])  # only checked here, the node reads it itself
    load_yaml_file(paths['synthetic_surface_config'])  # only checked here, node reads it itself

    # Folders of the generated phantom scenes (the same for every shape).
    mujoco_scene_directory = os.path.dirname(paths[f'mujoco_scene_{DEFAULT_PHANTOM_SHAPE}'])
    planning_scene_directory = os.path.dirname(paths[f'planning_scene_{DEFAULT_PHANTOM_SHAPE}'])

    # MuJoCo server: Franka's XML launch file, reused unchanged. The plugin config makes MuJoCo
    # load ros2_control with namespace '' and read robot_description from the node
    # robot_state_publisher, so that node name below must not change.
    mujoco_server = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(paths['mujoco_server_launch']),
        launch_arguments={
            'use_sim_time': 'true',
            # The scene files are named scene_phantom_<shape>.xml, so the file follows the
            # launch argument phantom_shape. A list of substitutions is joined to one string
            # when the launch runs: <folder>/scene_phantom_ + <shape> + .xml
            'modelfile': [
                os.path.join(mujoco_scene_directory, 'scene_phantom_'),
                LaunchConfiguration('phantom_shape'),
                '.xml'],
            'verbose': 'false',
            'ns': '',
            'unpause': LaunchConfiguration('unpause'),
            'mujoco_plugin_config': paths['sim_controllers_config'],
        }.items())

    # The URDF text. The xacro runs with no arguments because the defaults (no hand, joint 7 =
    # pi/4) are right. ParameterValue(value_type=str) stops launch from parsing the text as YAML.
    robot_description = {
        'robot_description': ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', paths['robot_xacro']]),
            value_type=str)}

    # The SRDF text: planning group, group states and disabled collision pairs for MoveIt.
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', paths['srdf_xacro']]),
            value_type=str)}

    # MoveIt 2.5 reads the IK solver of a group from robot_description_kinematics.<group>.
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Joint acceleration limits. MoveIt's robot model loader reads them from the parameters of the
    # node that builds the model, so every node with its own robot model needs them: move_group
    # (time parameterization of every plan), scan_path_executor (its MoveGroupInterface model)
    # and RViz (its MotionPlanning display).
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    ompl_planning_pipeline_config = build_ompl_planning_parameters(ompl_planning_yaml)

    # Trajectory execution: MoveIt sends trajectories to the controllers listed in our YAML.
    moveit_controllers = {
        'moveit_simple_controller_manager': moveit_controllers_yaml,
        'moveit_controller_manager': 'moveit_simple_controller_manager'
                                     '/MoveItSimpleControllerManager',
    }
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }
    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }
    use_sim_time = {'use_sim_time': True}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, use_sim_time])

    # Spawners ask the controller manager (started inside MuJoCo) to load and activate controllers.
    controller_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controller_name, '-c', '/controller_manager'],
            output='screen')
        for controller_name in ACTIVE_CONTROLLERS
    ]
    # The multi mode controller is only loaded (--inactive): it shares the joint effort command
    # interfaces with panda_arm_controller, so it must not be active together with it.
    multi_mode_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['multi_mode_controller', '-c', '/controller_manager', '--inactive'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('load_multi_mode_controller')))

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            use_sim_time,
        ])

    # One-shot node: waits for move_group's services, adds the table and phantom, then exits.
    # The scene file follows the launch argument phantom_shape, like the MuJoCo scene above: a
    # list of strings and substitutions is joined to one string when the launch runs:
    # <folder>/planning_scene_ + <shape> + .yaml. The file names its STL mesh relative to itself.
    planning_scene_publisher = Node(
        package='ultrasound_scan_execution',
        executable='planning_scene_publisher',
        name='planning_scene_publisher',
        output='screen',
        parameters=[
            {'scene_file': [
                os.path.join(planning_scene_directory, 'planning_scene_'),
                LaunchConfiguration('phantom_shape'),
                '.yaml']},
            use_sim_time],
        condition=IfCondition(LaunchConfiguration('load_planning_scene')))

    # Scan path executor: MoveGroupInterface inside the node reads the robot description, the SRDF
    # and the kinematics from the node's own parameters, so it gets the same three as move_group.
    # The node plans only when /scan/plan is called and moves the robot only on /scan/execute.
    scan_path_executor = Node(
        package='ultrasound_scan_execution',
        executable='scan_path_executor',
        name='scan_path_executor',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            paths['scan_executor_config'],
            use_sim_time,
        ],
        condition=IfCondition(LaunchConfiguration('start_scan_executor')))

    # Stand-in for the 3D camera: publishes the cloud once (transient local QoS). Later entries of
    # the parameters list override earlier ones, so the launch argument phantom_shape wins over
    # `shape` in the YAML and the cloud always matches the phantom MuJoCo shows.
    synthetic_surface_publisher = Node(
        package='ultrasound_scan_planning',
        executable='synthetic_surface_publisher',
        name='synthetic_surface_publisher',
        output='screen',
        parameters=[
            paths['synthetic_surface_config'],
            {'shape': LaunchConfiguration('phantom_shape')},
            use_sim_time,
        ])

    # RViz needs the same description, semantic, kinematics and OMPL parameters as move_group.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', paths['rviz_config']],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_planning_pipeline_config,
            use_sim_time,
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        declare_use_rviz,
        declare_unpause,
        declare_load_planning_scene,
        declare_load_multi_mode_controller,
        declare_start_scan_executor,
        declare_phantom_shape,
        mujoco_server,
        robot_state_publisher,
        *controller_spawners,
        multi_mode_controller_spawner,
        move_group,
        planning_scene_publisher,
        scan_path_executor,
        synthetic_surface_publisher,
        rviz,
    ])
