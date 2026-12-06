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
Tests of the ProbePosePublisher node, run in one process without launching anything.

How the harness works:
- Each test starts rclpy itself (a fixture) and shuts it down afterwards, so tests cannot
  influence each other.
- The node under test is created in the test process. Parameter values are given the same way
  as on the command line (--ros-args -p name:=value), passed to rclpy.init.
- A second, helper node plays the "robot": it publishes a static transform with a
  StaticTransformBroadcaster and listens on /scan/probe_pose.
- An executor is a loop that runs the callbacks of the nodes added to it. The test calls
  spin_once repeatedly until a message arrived or a time limit passed.
- Frame names start with test_ so a simulation running on the same machine cannot interfere.
"""

import math
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from ultrasound_scan_planning.probe_pose_publisher import ProbePosePublisher


@pytest.fixture
def start_rclpy():
    """Give the test a function that calls rclpy.init with parameter overrides; clean up after."""
    def start(**parameters):
        """Initialise rclpy, with every keyword argument handed over as a node parameter."""
        arguments = ['--ros-args']
        for name, value in parameters.items():
            arguments += ['-p', f'{name}:={value}']
        rclpy.init(args=arguments)

    yield start
    # Runs after the test, also when it failed. try_shutdown does nothing if rclpy is not
    # initialised (for example when the test never called start).
    rclpy.try_shutdown()


def spin_until(executor, condition, timeout_seconds):
    """Run the executor until condition() is true or the timeout passes; return condition()."""
    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline and not condition():
        executor.spin_once(timeout_sec=0.05)
    return condition()


def test_publishes_pose_of_known_transform(start_rclpy):
    """With a transform available, the node publishes its values on /scan/probe_pose."""
    start_rclpy(base_frame='test_base_frame', probe_tip_frame='test_probe_tip_frame',
                publish_rate_hz=20.0)
    node = ProbePosePublisher()

    # The fake robot: one static transform "test_probe_tip_frame sits at (0.1, 0.2, 0.3),
    # rotated 45 degrees about z, relative to test_base_frame". A static broadcaster
    # publishes once on /tf_static with transient-local QoS, so the node's listener gets it
    # even if it subscribes later.
    helper = Node('test_helper')
    expected = TransformStamped()
    expected.header.stamp = helper.get_clock().now().to_msg()
    expected.header.frame_id = 'test_base_frame'
    expected.child_frame_id = 'test_probe_tip_frame'
    expected.transform.translation.x = 0.1
    expected.transform.translation.y = 0.2
    expected.transform.translation.z = 0.3
    # Quaternion of a 45 degree rotation about z: (0, 0, sin(22.5 deg), cos(22.5 deg)).
    expected.transform.rotation.x = 0.0
    expected.transform.rotation.y = 0.0
    expected.transform.rotation.z = 0.3826834
    expected.transform.rotation.w = 0.9238795
    broadcaster = StaticTransformBroadcaster(helper)
    broadcaster.sendTransform(expected)

    received = []
    helper.create_subscription(PoseStamped, '/scan/probe_pose', received.append, 10)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    try:
        arrived = spin_until(executor, lambda: len(received) > 0, timeout_seconds=5.0)
    finally:
        executor.shutdown()
        node.destroy_node()
        helper.destroy_node()

    assert arrived, 'no message on /scan/probe_pose within 5 s'
    message = received[0]
    assert message.header.frame_id == 'test_base_frame'
    assert message.pose.position.x == pytest.approx(0.1, abs=1e-9)
    assert message.pose.position.y == pytest.approx(0.2, abs=1e-9)
    assert message.pose.position.z == pytest.approx(0.3, abs=1e-9)
    assert message.pose.orientation.x == pytest.approx(0.0, abs=1e-9)
    assert message.pose.orientation.y == pytest.approx(0.0, abs=1e-9)
    # tf2 normalises quaternions to length 1 when it stores a transform, and the rounded
    # values 0.3826834 and 0.9238795 are not exactly unit length. So the expected result is
    # the published quaternion divided by its length: q / sqrt(x^2 + y^2 + z^2 + w^2).
    length = math.sqrt(0.3826834 ** 2 + 0.9238795 ** 2)
    assert message.pose.orientation.z == pytest.approx(0.3826834 / length, abs=1e-9)
    assert message.pose.orientation.w == pytest.approx(0.9238795 / length, abs=1e-9)


@pytest.mark.parametrize('bad_rate', [0.0, -1.0])
def test_non_positive_rate_raises_value_error(start_rclpy, bad_rate):
    """A publish rate of zero or below is refused by the constructor with a ValueError."""
    start_rclpy(publish_rate_hz=bad_rate)
    with pytest.raises(ValueError, match='publish_rate_hz'):
        ProbePosePublisher()


def test_missing_transform_publishes_nothing(start_rclpy):
    """If nobody publishes the two frames, the node must not publish any pose."""
    start_rclpy(base_frame='test_missing_base_frame',
                probe_tip_frame='test_missing_tip_frame', publish_rate_hz=20.0)
    node = ProbePosePublisher()
    helper = Node('test_helper')

    received = []
    helper.create_subscription(PoseStamped, '/scan/probe_pose', received.append, 10)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    try:
        # The condition is never true, so this simply spins for the full 0.5 s.
        spin_until(executor, lambda: False, timeout_seconds=0.5)
    finally:
        executor.shutdown()
        node.destroy_node()
        helper.destroy_node()

    # Other publishers on /scan/probe_pose (a running simulation setup) must not cause a
    # false failure, so only messages in the frame of this node count.
    own_messages = [m for m in received if m.header.frame_id == 'test_missing_base_frame']
    assert own_messages == []
