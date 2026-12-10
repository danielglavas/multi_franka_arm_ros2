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
Helpers for the tests that need a rosbag: write a small bag of synthetic messages.

Shared by test_bag_reading.py and test_tracking_error_report.py, so that the bag-writing code
exists once. This file holds no tests.
"""

from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Pose, PoseArray
import rosbag2_py
from rclpy.serialization import serialize_message
from std_msgs.msg import String

CONTROLLER_STATE_TOPIC = '/panda_arm_controller/controller_state'
ROBOT_DESCRIPTION_TOPIC = '/robot_description'
PATH_POSES_TOPIC = '/scan/path_poses'


def make_controller_state(stamp_s, joint_names, commanded, actual):
    """Build a controller state message with the given stamp (seconds) and joint values."""
    message = JointTrajectoryControllerState()
    message.header.stamp.sec = int(stamp_s)
    message.header.stamp.nanosec = int(round((stamp_s - int(stamp_s)) * 1e9))
    message.joint_names = list(joint_names)
    message.reference.positions = [float(value) for value in commanded]
    message.feedback.positions = [float(value) for value in actual]
    return message


def make_pose_array(positions):
    """Build a PoseArray whose poses have the given (x, y, z) positions and no rotation."""
    message = PoseArray()
    message.header.frame_id = 'panda_link0'
    for x, y, z in positions:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.w = 1.0
        message.poses.append(pose)
    return message


def write_bag(bag_dir, controller_states=(), robot_description=None, pose_arrays=()):
    """
    Write a sqlite3 bag into bag_dir (which must not exist yet).

    controller_states: list of JointTrajectoryControllerState messages, written in order.
    robot_description: URDF text for /robot_description, or None to write no such topic.
    pose_arrays: list of PoseArray messages for /scan/path_poses.
    The receive time written to the bag is deliberately different from the header stamps (about
    5 s instead of the stamps of 10 s and more, with a different spacing), so a test can tell
    which of the two was used. The write times still increase, because the bag is read in
    write-time order.
    """
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))

    def add_topic(name, type_name):
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=name, type=type_name, serialization_format='cdr'))

    if controller_states:
        add_topic(CONTROLLER_STATE_TOPIC, 'control_msgs/msg/JointTrajectoryControllerState')
    if robot_description is not None:
        add_topic(ROBOT_DESCRIPTION_TOPIC, 'std_msgs/msg/String')
    if pose_arrays:
        add_topic(PATH_POSES_TOPIC, 'geometry_msgs/msg/PoseArray')

    for index, message in enumerate(controller_states):
        write_time_ns = 5_000_000_000 + index * 3_000_000
        writer.write(CONTROLLER_STATE_TOPIC, serialize_message(message), write_time_ns)
    if robot_description is not None:
        description_message = String()
        description_message.data = robot_description
        writer.write(ROBOT_DESCRIPTION_TOPIC, serialize_message(description_message),
                     4_000_000_000)
    for message in pose_arrays:
        writer.write(PATH_POSES_TOPIC, serialize_message(message), 6_000_000_000)
    # The writer finishes the bag (writes metadata.yaml) when it is destroyed at function exit.
