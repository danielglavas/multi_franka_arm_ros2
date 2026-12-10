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
Read a recorded scan run from a rosbag (the only module of this package that reads bags).

The recording holds the topics in RECORDED_TOPICS. The report only needs three of them:
    controller_state  the commanded (reference) and the measured (feedback) joint positions,
                      both in ONE message, so no clock alignment between the two is needed;
    robot_description the URDF, for the forward kinematics;
    path_poses        the scan poses, for the line deviation.
The other topics are recorded only for later analysis.
"""

from dataclasses import dataclass
import os
from typing import List, Optional

import numpy
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

CONTROLLER_STATE_TOPIC = '/panda_arm_controller/controller_state'
ROBOT_DESCRIPTION_TOPIC = '/robot_description'
PATH_POSES_TOPIC = '/scan/path_poses'

# Every topic that record_tracking_run records. Used by both command-line tools.
RECORDED_TOPICS = (
    CONTROLLER_STATE_TOPIC,
    ROBOT_DESCRIPTION_TOPIC,
    PATH_POSES_TOPIC,
    '/joint_states',
    '/tf',
    '/tf_static',
)


@dataclass
class RecordedRun:
    """
    The data of one recording that the report needs.

    times_s: (N,) seconds, from the header stamp of the controller state messages.
    joint_names: the J joints of the controller, in message order.
    commanded_joint_positions: (N, J) radians, the controller reference.
    actual_joint_positions: (N, J) radians, the measured feedback.
    robot_description: URDF text of the last /robot_description message, or None.
    path_pose_positions: (M, 3) metres, positions of the last /scan/path_poses message, or None.
    dropped_sample_count: controller state messages dropped because their stamp was not later
        than the previous kept one.
    distinct_path_pose_list_count: how many different pose lists /scan/path_poses carried (0 if
        none). More than 1 means the run was recorded across several path changes.
    """

    times_s: numpy.ndarray
    joint_names: List[str]
    commanded_joint_positions: numpy.ndarray
    actual_joint_positions: numpy.ndarray
    robot_description: Optional[str]
    path_pose_positions: Optional[numpy.ndarray]
    dropped_sample_count: int
    distinct_path_pose_list_count: int = 0


def _check_point_field(point_positions, field_name: str, joint_names: List[str]) -> None:
    """Raise ValueError if a JointTrajectoryPoint positions field does not match joint_names."""
    if len(point_positions) == 0:
        raise ValueError(
            f'{CONTROLLER_STATE_TOPIC}: field {field_name} is empty '
            f'(joint_names has {len(joint_names)} entries)')
    if len(point_positions) != len(joint_names):
        raise ValueError(
            f'{CONTROLLER_STATE_TOPIC}: field {field_name} has {len(point_positions)} values '
            f'but joint_names has {len(joint_names)}')


def read_tracking_bag(bag_path) -> RecordedRun:
    """
    Read the bag directory bag_path and return the RecordedRun.

    The sample time is the header stamp of the controller state (seconds + nanoseconds * 1e-9),
    not the time the bag recorded the message. A sample whose stamp is not later than the
    previous kept one is dropped and counted. Raises ValueError, naming the topic or field,
    if the bag does not exist, holds no controller state, changes joint_names between messages,
    or has a reference/feedback positions field that is empty or of the wrong length.
    """
    bag_path = str(bag_path)
    if not os.path.exists(bag_path):
        raise ValueError(f'bag {bag_path} does not exist')

    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('cdr', 'cdr'))
    except RuntimeError as error:
        raise ValueError(f'cannot open {bag_path} as a sqlite3 rosbag: {error}')
    message_class_by_topic = {
        topic_info.name: get_message(topic_info.type)
        for topic_info in reader.get_all_topics_and_types()
        if topic_info.name in (CONTROLLER_STATE_TOPIC, ROBOT_DESCRIPTION_TOPIC, PATH_POSES_TOPIC)
    }

    times_s = []
    commanded_rows = []
    actual_rows = []
    joint_names = None
    dropped_sample_count = 0
    robot_description = None
    last_path_pose_message = None
    distinct_path_pose_lists = set()

    while reader.has_next():
        topic_name, serialized_data, _receive_time_ns = reader.read_next()
        if topic_name not in message_class_by_topic:
            continue  # recorded for later analysis, not needed here
        message = deserialize_message(serialized_data, message_class_by_topic[topic_name])

        if topic_name == ROBOT_DESCRIPTION_TOPIC:
            robot_description = message.data
        elif topic_name == PATH_POSES_TOPIC:
            last_path_pose_message = message
            # The full pose (position and orientation) decides whether two lists differ.
            distinct_path_pose_lists.add(tuple(
                (pose.position.x, pose.position.y, pose.position.z,
                 pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
                for pose in message.poses))
        else:
            message_joint_names = list(message.joint_names)
            if joint_names is None:
                joint_names = message_joint_names
            elif message_joint_names != joint_names:
                raise ValueError(
                    f'{CONTROLLER_STATE_TOPIC}: joint_names changed between messages '
                    f'({joint_names} then {message_joint_names})')
            _check_point_field(message.reference.positions, 'reference.positions', joint_names)
            _check_point_field(message.feedback.positions, 'feedback.positions', joint_names)

            stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if times_s and stamp_s <= times_s[-1]:
                dropped_sample_count += 1
                continue
            times_s.append(stamp_s)
            commanded_rows.append(list(message.reference.positions))
            actual_rows.append(list(message.feedback.positions))

    if not times_s:
        raise ValueError(f'bag {bag_path} has no messages on topic {CONTROLLER_STATE_TOPIC}')

    path_pose_positions = None
    if last_path_pose_message is not None:
        path_pose_positions = numpy.array(
            [[pose.position.x, pose.position.y, pose.position.z]
             for pose in last_path_pose_message.poses], dtype=float).reshape(-1, 3)

    return RecordedRun(
        times_s=numpy.array(times_s),
        joint_names=joint_names,
        commanded_joint_positions=numpy.array(commanded_rows),
        actual_joint_positions=numpy.array(actual_rows),
        robot_description=robot_description,
        path_pose_positions=path_pose_positions,
        dropped_sample_count=dropped_sample_count,
        distinct_path_pose_list_count=len(distinct_path_pose_lists),
    )
