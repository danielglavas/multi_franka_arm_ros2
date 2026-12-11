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
Node that stands in for the 3D camera: it publishes a point cloud of a known shape (P3-T1).

The cloud goes to /scan/surface_cloud (sensor_msgs/PointCloud2, fields x, y, z as float32,
metres, frame panda_link0). The later steps (surface processing, path generation) only see this
topic, so in Phase 6 the real camera replaces this node and nothing else changes. MuJoCo shows
the same shape as a phantom (scene_phantom_<shape>.xml), so cloud and phantom can be compared.

The shape and its noise come from synthetic_surfaces.py (no ROS there). This node only reads
the parameters, shifts the points to the place of the phantom, and publishes them once.

Start it with:
    ros2 run ultrasound_scan_planning synthetic_surface_publisher
Try more noise next to RViz:
    ros2 run ultrasound_scan_planning synthetic_surface_publisher --ros-args -p noise_std_m:=0.005
"""

import sys

import numpy as np
import rclpy
import rclpy.logging
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from ultrasound_scan_planning.synthetic_surfaces import (
    add_gaussian_noise, sample_surface, SurfaceSettings)

# Name of the topic. Fixed by docs/project/ARCHITECTURE.md section 5, so it is not a parameter.
SURFACE_CLOUD_TOPIC = '/scan/surface_cloud'

# Every parameter of the node with its default value. The YAML file
# ultrasound_scan_bringup/config/synthetic_surface.yaml repeats these values (with comments), and
# a test checks that both are equal. Lengths in metres, angles in degrees.
DEFAULT_PARAMETERS = {
    'frame_id': 'panda_link0',              # frame of the cloud
    'shape': 'arched_block',                # one of SHAPES in synthetic_surfaces.py
    'base_center_m': [0.5, 0.0, 0.0],       # middle of the bottom face, in frame_id
    'phantom_size_m': [0.19, 0.26, 0.125],  # full size x, y, z of the block (CIRS 057A)
    'arch_radius_m': 1.0,                   # radius of the arched top
    'arch_ridge_axis': 'x',                 # axis the straight lines of the arch run along
    'cylinder_radius_m': 0.04,              # forearm-like cylinder
    'cylinder_length_m': 0.25,              # along y
    'max_slope_deg': 60.0,                  # steeper points are left out
    'point_spacing_m': 0.002,               # grid spacing in x and y
    'noise_std_m': 0.001,                   # standard deviation of the noise per axis
    'random_seed': 0,                       # same seed, same noise
}


def require_three_entries(parameter_name, values):
    """Return the values as a tuple of three floats, or raise ValueError naming the parameter."""
    if len(values) != 3:
        raise ValueError(
            f'Parameter {parameter_name} must have 3 entries (x, y, z), got {list(values)}')
    return tuple(float(value) for value in values)


class SyntheticSurfacePublisher(Node):
    """Publish one point cloud of a synthetic surface with noise, in the robot base frame."""

    def __init__(self):
        """Declare the parameters, build the cloud, publish it once. Raises ValueError."""
        super().__init__('synthetic_surface_publisher')

        # Declare every parameter with its default, then read the current value (default, or an
        # override from a YAML file or the command line).
        for name, default_value in DEFAULT_PARAMETERS.items():
            self.declare_parameter(name, default_value)
        values = {name: self.get_parameter(name).value for name in DEFAULT_PARAMETERS}

        try:
            cloud = self.build_cloud(values)
        except ValueError:
            # The node already exists at this point, so release it before giving up.
            # main() catches the ValueError, logs it and exits with code 1.
            self.destroy_node()
            raise

        # QoS (quality of service) of this topic: reliable (resend if lost), keep the last 1
        # message, and durability "transient local". Transient local means the publisher keeps
        # its last message and hands it to every subscriber that connects LATER. That is why one
        # publish in the constructor is enough and no timer is needed: RViz, or the path
        # generator started a minute later, still receives the cloud. (With the default
        # "volatile" durability a late subscriber would get nothing.) A subscriber must ask for
        # transient local too, or it will not get the stored message.
        cloud_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1)
        self.cloud_publisher = self.create_publisher(PointCloud2, SURFACE_CLOUD_TOPIC, cloud_qos)
        self.cloud_publisher.publish(cloud)

        self.get_logger().info(
            f"Published shape '{values['shape']}' with {cloud.width} points in frame "
            f"'{cloud.header.frame_id}' on {SURFACE_CLOUD_TOPIC}")

    def build_cloud(self, values):
        """
        Return the PointCloud2 for the parameter values (a dict). Raises ValueError.

        Steps: sample the noise-free surface in the phantom frame, add the noise, then shift by
        base_center_m so the points are in frame_id.
        """
        base_center_m = np.array(require_three_entries('base_center_m', values['base_center_m']))
        phantom_size_m = require_three_entries('phantom_size_m', values['phantom_size_m'])

        settings = SurfaceSettings(
            phantom_size_m=phantom_size_m,
            arch_radius_m=values['arch_radius_m'],
            arch_ridge_axis=values['arch_ridge_axis'],
            cylinder_radius_m=values['cylinder_radius_m'],
            cylinder_length_m=values['cylinder_length_m'],
            max_slope_deg=values['max_slope_deg'])
        points_in_phantom_frame, _ = sample_surface(
            values['shape'], settings, values['point_spacing_m'])
        noisy_points = add_gaussian_noise(
            points_in_phantom_frame, values['noise_std_m'], values['random_seed'])
        points_in_frame = noisy_points + base_center_m

        # The message stores float32 (the camera standard). The stamp is the node's clock: 0 until
        # /clock arrives in simulation, which is harmless because the cloud is in a fixed frame.
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = values['frame_id']
        return point_cloud2.create_cloud_xyz32(header, points_in_frame.astype(np.float32))


def main(args=None):
    """Run the node until Ctrl+C and return the process exit code (0 ok, 1 bad parameter)."""
    rclpy.init(args=args)

    node = None
    exit_code = 0
    try:
        node = SyntheticSurfacePublisher()
        # spin keeps the process alive, so the stored cloud stays available to late subscribers.
        rclpy.spin(node)
    except ValueError as error:
        # Bad parameter value (see the constructor). Log it and report failure to the shell.
        rclpy.logging.get_logger('synthetic_surface_publisher').error(str(error))
        exit_code = 1
    except KeyboardInterrupt:
        # Ctrl+C is the normal way to stop this node, so no error message.
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return exit_code


if __name__ == '__main__':
    sys.exit(main())
