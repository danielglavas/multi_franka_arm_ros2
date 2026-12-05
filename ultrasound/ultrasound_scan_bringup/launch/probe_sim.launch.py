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
Launch file: MuJoCo simulation of the Panda with the placeholder ultrasound probe.

SIMULATION ONLY. Nothing here can reach the real robot: only the MuJoCo hardware plugin is used.

It starts:
  - the MuJoCo server (Franka's own launch file, reused unchanged) with the probe scene,
  - robot_state_publisher with the probe URDF (so Slicer and RViz see the probe),
  - the controller spawners for joint_state_broadcaster and franka_robot_state_broadcaster,
  - optionally RViz.

It is our own version of franka_bringup/launch/sim/franka_sim.launch.py, which is hard-wired to
the gripper model. No motion controller is started: the arm links use gravity compensation, so
the arm holds its pose and can be dragged in the MuJoCo viewer.

Left out compared with franka_sim.launch.py:
  - joint_state_publisher: it only merged the gripper joint states, and there is no gripper here.
  - rosbridge: not needed by Slicer (SlicerROS2 is a ROS 2 node).
  - tf2_publisher/franka_pub and cartesian_impedance_controller: no motion control yet.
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

# Controllers started by a spawner. joint_state_broadcaster publishes /joint_states (Slicer needs
# it for tf); franka_robot_state_broadcaster publishes o_t_ee, used to check the probe_tip pose.
SPAWNED_CONTROLLERS = ('joint_state_broadcaster', 'franka_robot_state_broadcaster')


def probe_sim_file_paths() -> dict:
    """Return the absolute paths of the five files this launch file uses, by purpose."""
    probe_description_share = get_package_share_directory('ultrasound_probe_description')
    franka_bringup_share = get_package_share_directory('franka_bringup')
    franka_description_share = get_package_share_directory('franka_description')
    return {
        'robot_xacro': os.path.join(
            probe_description_share, 'urdf', 'panda_probe_sim.urdf.xacro'),
        'mujoco_scene': os.path.join(probe_description_share, 'mujoco', 'scene_probe.xml'),
        'mujoco_server_launch': os.path.join(
            franka_bringup_share, 'launch', 'sim', 'launch_mujoco_ros_server.launch'),
        'controller_config': os.path.join(
            franka_bringup_share, 'config', 'sim', 'single_sim_controllers.yaml'),
        'rviz_config': os.path.join(franka_description_share, 'rviz', 'visualize_franka.rviz'),
    }


def generate_launch_description() -> LaunchDescription:
    """Build the launch description: arguments, MuJoCo server, state publisher, spawners, RViz."""
    paths = probe_sim_file_paths()

    # Launch arguments. MuJoCo starts paused by default, like the other sim launch files.
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='false', description='Also start RViz.')
    declare_unpause = DeclareLaunchArgument(
        'unpause', default_value='false',
        description='Start the MuJoCo simulation running instead of paused.')

    # MuJoCo server: Franka's XML launch file, reused unchanged. The plugin config (the YAML)
    # makes MuJoCo load ros2_control with namespace '' and read robot_description from the node
    # robot_state_publisher, so that node name below must not change.
    mujoco_server = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(paths['mujoco_server_launch']),
        launch_arguments={
            'use_sim_time': 'true',
            'modelfile': paths['mujoco_scene'],
            'verbose': 'false',
            'ns': '',
            'unpause': LaunchConfiguration('unpause'),
            'mujoco_plugin_config': paths['controller_config'],
        }.items())

    # robot_state_publisher with the probe URDF. The xacro runs with no arguments because the
    # defaults (hand=false, joint 7 = pi/4) are already right. ParameterValue(value_type=str)
    # stops launch from parsing the URDF text as YAML.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command([FindExecutable(name='xacro'), ' ', paths['robot_xacro']]),
                value_type=str),
            'use_sim_time': True,
        }])

    # Spawners ask the controller manager (started inside MuJoCo) to load and activate controllers.
    # Without them the controllers are only defined in the YAML, not running.
    controller_spawners = [
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controller_name, '-c', '/controller_manager'],
            output='screen')
        for controller_name in SPAWNED_CONTROLLERS
    ]

    # Optional RViz. use_sim_time makes it follow MuJoCo's /clock.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['--display-config', paths['rviz_config']],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        declare_use_rviz,
        declare_unpause,
        mujoco_server,
        robot_state_publisher,
        *controller_spawners,
        rviz,
    ])
