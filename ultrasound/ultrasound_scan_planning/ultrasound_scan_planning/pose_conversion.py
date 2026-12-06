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
Convert a tf transform into a pose message (pure logic, no ROS node code).

Why this lives in its own file: the conversion is plain data copying. If it sat inside the
node, a test would have to start rclpy and a tf buffer just to check a few numbers. Here it
only imports message classes (simple Python data containers), so a test can call the
function directly, with no running ROS graph (ARCHITECTURE.md section 1: logic separate
from ROS).
"""

from geometry_msgs.msg import PoseStamped, TransformStamped


def transform_to_pose_stamped(transform_stamped: TransformStamped) -> PoseStamped:
    """
    Return the transform as a PoseStamped, copying every value into new messages.

    A TransformStamped from tf says "child frame C sits at this translation and rotation
    relative to parent frame P". The same numbers, read as "where is C in P", are a pose:
    a position plus an orientation. So the numbers carry over unchanged; only the message
    layout differs (translation -> position, rotation -> orientation).

    The input is not modified. The output shares no sub-message objects with the input,
    because every field is copied one by one.
    """
    pose_stamped = PoseStamped()

    # header.stamp is the time the transform is valid for (seconds + nanoseconds).
    # header.frame_id is the frame the pose is expressed in; for a transform that is the
    # parent frame (the target frame of the lookup).
    pose_stamped.header.stamp.sec = transform_stamped.header.stamp.sec
    pose_stamped.header.stamp.nanosec = transform_stamped.header.stamp.nanosec
    pose_stamped.header.frame_id = transform_stamped.header.frame_id

    # Position in metres, in the header frame.
    pose_stamped.pose.position.x = transform_stamped.transform.translation.x
    pose_stamped.pose.position.y = transform_stamped.transform.translation.y
    pose_stamped.pose.position.z = transform_stamped.transform.translation.z

    # Orientation as a unit quaternion (x, y, z, w), no unit; w = 1 means "no rotation".
    pose_stamped.pose.orientation.x = transform_stamped.transform.rotation.x
    pose_stamped.pose.orientation.y = transform_stamped.transform.rotation.y
    pose_stamped.pose.orientation.z = transform_stamped.transform.rotation.z
    pose_stamped.pose.orientation.w = transform_stamped.transform.rotation.w

    return pose_stamped
