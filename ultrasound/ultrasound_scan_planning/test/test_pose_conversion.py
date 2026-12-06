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
Tests of pose_conversion.transform_to_pose_stamped.

These tests need no rclpy and no running ROS graph: the function only copies numbers between
message objects, so the tests build messages by hand and compare fields.
"""

from geometry_msgs.msg import TransformStamped
from ultrasound_scan_planning.pose_conversion import transform_to_pose_stamped


def make_transform(translation, rotation, sec=0, nanosec=0, frame_id='parent'):
    """Build a TransformStamped from (x, y, z) and (x, y, z, w) tuples."""
    transform_stamped = TransformStamped()
    transform_stamped.header.stamp.sec = sec
    transform_stamped.header.stamp.nanosec = nanosec
    transform_stamped.header.frame_id = frame_id
    transform_stamped.child_frame_id = 'child'
    (transform_stamped.transform.translation.x,
     transform_stamped.transform.translation.y,
     transform_stamped.transform.translation.z) = translation
    (transform_stamped.transform.rotation.x,
     transform_stamped.transform.rotation.y,
     transform_stamped.transform.rotation.z,
     transform_stamped.transform.rotation.w) = rotation
    return transform_stamped


def test_values_and_header_are_copied():
    """Position, orientation, stamp and frame_id of the output equal the input exactly."""
    transform_stamped = make_transform(
        (0.1, -0.2, 0.3), (0.0, 0.7071068, 0.0, 0.7071068),
        sec=12, nanosec=345, frame_id='test_base')

    pose_stamped = transform_to_pose_stamped(transform_stamped)

    # Exact equality is right here: the values are copied, not calculated.
    assert pose_stamped.pose.position.x == 0.1
    assert pose_stamped.pose.position.y == -0.2
    assert pose_stamped.pose.position.z == 0.3
    assert pose_stamped.pose.orientation.x == 0.0
    assert pose_stamped.pose.orientation.y == 0.7071068
    assert pose_stamped.pose.orientation.z == 0.0
    assert pose_stamped.pose.orientation.w == 0.7071068
    assert pose_stamped.header.stamp.sec == 12
    assert pose_stamped.header.stamp.nanosec == 345
    assert pose_stamped.header.frame_id == 'test_base'


def test_identity_transform_gives_identity_pose():
    """No translation and no rotation gives position 0 and the quaternion (0, 0, 0, 1)."""
    transform_stamped = make_transform((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))

    pose_stamped = transform_to_pose_stamped(transform_stamped)

    assert (pose_stamped.pose.position.x, pose_stamped.pose.position.y,
            pose_stamped.pose.position.z) == (0.0, 0.0, 0.0)
    assert (pose_stamped.pose.orientation.x, pose_stamped.pose.orientation.y,
            pose_stamped.pose.orientation.z, pose_stamped.pose.orientation.w) == (
        0.0, 0.0, 0.0, 1.0)


def test_changing_input_afterwards_does_not_change_output():
    """The output is an independent copy: editing the input later leaves it untouched."""
    transform_stamped = make_transform((0.1, -0.2, 0.3), (0.0, 0.0, 0.0, 1.0), sec=5)

    pose_stamped = transform_to_pose_stamped(transform_stamped)

    transform_stamped.transform.translation.x = 99.0
    transform_stamped.transform.rotation.w = 0.5
    transform_stamped.header.stamp.sec = 77
    transform_stamped.header.frame_id = 'changed'

    assert pose_stamped.pose.position.x == 0.1
    assert pose_stamped.pose.orientation.w == 1.0
    assert pose_stamped.header.stamp.sec == 5
    assert pose_stamped.header.frame_id == 'parent'
