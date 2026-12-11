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
Tests of the SyntheticSurfacePublisher node (P3-T1), run in one process without launching.

How the harness works (same as test_probe_pose_publisher.py):
- A fixture starts rclpy with parameter overrides (--ros-args -p name:=value) and shuts it down
  after the test.
- The node publishes ONCE, in its constructor. The test creates the subscriber AFTER the node,
  so it only receives the cloud if the transient local durability works, which is the point.
- frame_id is test_surface_frame, so a simulation running on the same machine cannot interfere:
  only clouds in that frame count.
"""

import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from ultrasound_scan_planning.synthetic_surface_publisher import (
    DEFAULT_PARAMETERS, SyntheticSurfacePublisher)
from ultrasound_scan_planning.synthetic_surfaces import sample_surface, SurfaceSettings

TEST_FRAME = 'test_surface_frame'


@pytest.fixture
def start_rclpy():
    """Give the test a function that calls rclpy.init with parameter overrides; clean up after."""
    def start(**parameters):
        """Initialise rclpy, with every keyword argument handed over as a node parameter."""
        arguments = ['--ros-args', '-p', f'frame_id:={TEST_FRAME}']
        for name, value in parameters.items():
            arguments += ['-p', f'{name}:={value}']
        rclpy.init(args=arguments)

    yield start
    rclpy.try_shutdown()


def receive_cloud_after_publishing(node, timeout_seconds=5.0):
    """
    Subscribe with transient local QoS (after the node has published) and return the cloud.

    Returns None if no cloud in TEST_FRAME arrived within the time limit.
    """
    helper = Node('test_helper')
    received = []
    cloud_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST, depth=1)
    helper.create_subscription(PointCloud2, '/scan/surface_cloud', received.append, cloud_qos)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    deadline = time.monotonic() + timeout_seconds
    try:
        while time.monotonic() < deadline and not any(
                cloud.header.frame_id == TEST_FRAME for cloud in received):
            executor.spin_once(timeout_sec=0.05)
    finally:
        executor.shutdown()
        node.destroy_node()
        helper.destroy_node()
    own_clouds = [cloud for cloud in received if cloud.header.frame_id == TEST_FRAME]
    return own_clouds[0] if own_clouds else None


def test_late_subscriber_gets_the_cloud(start_rclpy):
    """A subscriber created after the node published still gets the cloud (frame, fields, N)."""
    start_rclpy()
    node = SyntheticSurfacePublisher()
    cloud = receive_cloud_after_publishing(node)

    assert cloud is not None, 'no cloud received by a late subscriber within 5 s'
    assert cloud.header.frame_id == TEST_FRAME
    assert [field.name for field in cloud.fields] == ['x', 'y', 'z']
    assert all(field.datatype == 7 for field in cloud.fields)  # 7 = FLOAT32
    settings = SurfaceSettings(
        phantom_size_m=tuple(DEFAULT_PARAMETERS['phantom_size_m']),
        arch_radius_m=DEFAULT_PARAMETERS['arch_radius_m'],
        arch_ridge_axis=DEFAULT_PARAMETERS['arch_ridge_axis'],
        max_slope_deg=DEFAULT_PARAMETERS['max_slope_deg'])
    expected_points, _ = sample_surface(
        DEFAULT_PARAMETERS['shape'], settings, DEFAULT_PARAMETERS['point_spacing_m'])
    assert cloud.width * cloud.height == len(expected_points)


@pytest.mark.parametrize('shape', ['plane', 'cylinder', 'ellipsoid_cap', 'arched_block'])
def test_without_noise_values_equal_sample_surface_plus_base_center(start_rclpy, shape):
    """With noise 0, the cloud is the noise-free surface shifted by base_center_m (1e-6 m)."""
    start_rclpy(shape=shape, noise_std_m=0.0, base_center_m='[0.4,-0.1,0.02]')
    node = SyntheticSurfacePublisher()
    cloud = receive_cloud_after_publishing(node)

    assert cloud is not None
    published = point_cloud2.read_points_numpy(cloud, field_names=['x', 'y', 'z'])
    settings = SurfaceSettings(
        phantom_size_m=tuple(DEFAULT_PARAMETERS['phantom_size_m']),
        arch_radius_m=DEFAULT_PARAMETERS['arch_radius_m'],
        arch_ridge_axis=DEFAULT_PARAMETERS['arch_ridge_axis'],
        cylinder_radius_m=DEFAULT_PARAMETERS['cylinder_radius_m'],
        cylinder_length_m=DEFAULT_PARAMETERS['cylinder_length_m'],
        max_slope_deg=DEFAULT_PARAMETERS['max_slope_deg'])
    expected, _ = sample_surface(shape, settings, DEFAULT_PARAMETERS['point_spacing_m'])
    expected = expected + np.array([0.4, -0.1, 0.02])
    assert published.shape == expected.shape
    assert np.abs(published - expected).max() < 1e-6


def test_noise_moves_the_points(start_rclpy):
    """With the default noise of 1 mm the points differ from the noise-free ones."""
    start_rclpy(shape='plane')
    node = SyntheticSurfacePublisher()
    cloud = receive_cloud_after_publishing(node)

    assert cloud is not None
    published = point_cloud2.read_points_numpy(cloud, field_names=['x', 'y', 'z'])
    heights = published[:, 2]
    # The plane top is at 0.125 m; noise of 1 mm per axis spreads the heights by about that much.
    assert heights.std() == pytest.approx(0.001, rel=0.1)


@pytest.mark.parametrize('bad_parameters', [
    {'shape': 'sphere'},
    {'point_spacing_m': 0.0},
    {'base_center_m': '[0.5,0.0]'},
    {'phantom_size_m': '[0.19,0.26]'},
])
def test_bad_parameters_raise_value_error(start_rclpy, bad_parameters):
    """A bad shape, spacing, or a vector without 3 entries makes the constructor raise."""
    start_rclpy(**bad_parameters)
    with pytest.raises(ValueError):
        SyntheticSurfacePublisher()


def test_two_entry_base_center_names_the_parameter(start_rclpy):
    """The error for a two-entry base_center_m names the parameter."""
    start_rclpy(base_center_m='[0.5,0.0]')
    with pytest.raises(ValueError, match='base_center_m'):
        SyntheticSurfacePublisher()
