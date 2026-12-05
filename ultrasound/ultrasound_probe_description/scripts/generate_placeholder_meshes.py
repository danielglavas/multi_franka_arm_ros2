#!/usr/bin/env python3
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
Generate the placeholder STL meshes of the probe, the camera and the probe mount.

The sizes come from config/probe_geometry.yaml, the same file that urdf/probe.xacro reads, so
the visual meshes and the URDF cannot disagree. All STL files are binary (RViz refuses ASCII
STL files), in metres, with outward-facing triangles (counter-clockwise seen from outside).

Usage: generate_placeholder_meshes.py [--config YAML] [--output-dir DIR]
"""

import argparse
import io
import math
from pathlib import Path
import struct
import sys

import numpy as np
import yaml

# Tilt range in which the wedge cross-section of the mount stays a convex four-corner shape.
MAXIMUM_TILT_DEG = 45.0

# Keys that must be strictly positive, as (section, key) pairs of the YAML file.
POSITIVE_KEYS = (
    ('mount', 'thickness_z_m'),
    ('mount', 'width_x_m'),
    ('mount', 'extent_minus_y_m'),
    ('mount', 'mass_kg'),
    ('probe', 'size_x_m'),
    ('probe', 'size_y_m'),
    ('probe', 'size_z_m'),
    ('probe', 'mass_kg'),
    ('camera', 'depth_m'),
    ('camera', 'width_m'),
    ('camera', 'height_m'),
    ('camera', 'mass_kg'),
    ('camera', 'gap_to_probe_y_m'),
    ('camera', 'drop_below_mount_z_m'),
)


def validate_config(config):
    """Raise ValueError if a size or mass is not positive or the tilt is outside [0, 45) deg."""
    for section, key in POSITIVE_KEYS:
        try:
            value = config[section][key]
        except (KeyError, TypeError):
            raise ValueError(f'probe geometry is missing the entry {section}.{key}') from None
        if not value > 0.0:
            raise ValueError(f'{section}.{key} must be positive, got {value}')
    if 'yaw_on_flange_deg' not in config['mount']:
        raise ValueError('probe geometry is missing the entry mount.yaw_on_flange_deg')
    try:
        tilt_deg = config['camera']['tilt_about_x_deg']
    except KeyError:
        raise ValueError('probe geometry is missing the entry camera.tilt_about_x_deg') from None
    if not 0.0 <= tilt_deg < MAXIMUM_TILT_DEG:
        raise ValueError(
            f'camera.tilt_about_x_deg must be in [0, {MAXIMUM_TILT_DEG}) degrees, got {tilt_deg}'
        )


def load_config(config_path):
    """Read the geometry YAML file, check it and return it as nested dictionaries."""
    with open(config_path, encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    validate_config(config)
    return config


def prism_triangles(polygon_yz, x_min, x_max):
    """
    Return the triangles of a closed prism, shape (N, 3, 3), in metres.

    The prism is the convex polygon polygon_yz (list of (y, z) corners, either winding order)
    extruded along x from x_min to x_max. Every triangle is wound counter-clockwise seen from
    outside, so its normal (b - a) x (c - a) points out of the solid.
    """
    polygon = np.asarray(polygon_yz, dtype=float)
    # Shoelace formula: twice the signed area is the sum of y_i * z_(i+1) - y_(i+1) * z_i.
    # Positive means counter-clockwise in the (y, z) plane, which is seen from +x.
    next_corners = np.roll(polygon, -1, axis=0)
    twice_signed_area = np.sum(
        polygon[:, 0] * next_corners[:, 1] - next_corners[:, 0] * polygon[:, 1])
    if twice_signed_area == 0.0:
        raise ValueError('prism polygon has zero area')
    if twice_signed_area < 0.0:
        polygon = polygon[::-1]

    def point(x_value, corner):
        return [x_value, corner[0], corner[1]]

    triangles = []
    corner_count = len(polygon)
    # End caps, fan-triangulated from corner 0. The +x cap keeps the counter-clockwise order
    # (normal +x); the -x cap uses the reversed order (normal -x).
    for index in range(1, corner_count - 1):
        triangles.append([point(x_max, polygon[0]), point(x_max, polygon[index]),
                          point(x_max, polygon[index + 1])])
        triangles.append([point(x_min, polygon[0]), point(x_min, polygon[index + 1]),
                          point(x_min, polygon[index])])
    # Side faces. For the edge from corner a to corner b of a counter-clockwise polygon the
    # outward normal is (0, dz, -dy). The orders (a_min, b_max, a_max) and (a_min, b_min, b_max)
    # give exactly that normal.
    for index in range(corner_count):
        start = polygon[index]
        end = polygon[(index + 1) % corner_count]
        start_min = point(x_min, start)
        start_max = point(x_max, start)
        end_min = point(x_min, end)
        end_max = point(x_max, end)
        triangles.append([start_min, end_max, start_max])
        triangles.append([start_min, end_min, end_max])
    return np.array(triangles, dtype=float)


def box_triangles(center_xyz, size_xyz):
    """Return the 12 outward-wound triangles of an axis-aligned box, shape (12, 3, 3)."""
    center_x, center_y, center_z = center_xyz
    size_x, size_y, size_z = size_xyz
    rectangle_yz = [
        (center_y - size_y / 2, center_z - size_z / 2),
        (center_y + size_y / 2, center_z - size_z / 2),
        (center_y + size_y / 2, center_z + size_z / 2),
        (center_y - size_y / 2, center_z + size_z / 2),
    ]
    return prism_triangles(rectangle_yz, center_x - size_x / 2, center_x + size_x / 2)


def pivot_point_in_mount(config):
    """
    Return the camera's pivot edge P = (0, y, z) in probe_mount coordinates, in metres.

    P_y = probe_size_y / 2 + gap, so the camera's -y face is 'gap' away from the probe's +y face.
    P_z = mount_thickness + drop, the pivot edge lies 'drop' below the mount's bottom face.
    """
    pivot_y = config['probe']['size_y_m'] / 2 + config['camera']['gap_to_probe_y_m']
    pivot_z = config['mount']['thickness_z_m'] + config['camera']['drop_below_mount_z_m']
    return np.array([0.0, pivot_y, pivot_z])


def mount_block_center_and_size(config):
    """
    Return (center, size) of the mount block in probe_mount coordinates, in metres.

    The block spans x in [-W/2, W/2], y in [-extent_minus_y, y_max] with y_max = P_y + camera
    height, and z in [0, thickness].
    """
    pivot = pivot_point_in_mount(config)
    y_max = pivot[1] + config['camera']['height_m']
    y_min = -config['mount']['extent_minus_y_m']
    thickness = config['mount']['thickness_z_m']
    center = (0.0, (y_max + y_min) / 2, thickness / 2)
    size = (config['mount']['width_x_m'], y_max - y_min, thickness)
    return center, size


def wedge_polygon_yz(config):
    """
    Return the (y, z) corners of the wedge cross-section in probe_mount coordinates.

    The wedge fills the space between the mount's bottom face (z = t) and the top face of the
    tilted camera. That face runs from the pivot P to P + h * (cos(tilt), sin(tilt)) in (y, z).
    """
    pivot = pivot_point_in_mount(config)
    tilt = math.radians(config['camera']['tilt_about_x_deg'])
    height = config['camera']['height_m']
    thickness = config['mount']['thickness_z_m']
    return [
        (pivot[1], thickness),
        (pivot[1], pivot[2]),
        (pivot[1] + height * math.cos(tilt), pivot[2] + height * math.sin(tilt)),
        (pivot[1] + height * math.cos(tilt), thickness),
    ]


def mount_geometry(config):
    """Return the triangles of probe_mount.stl: the mount block plus the wedge, (N, 3, 3)."""
    center, size = mount_block_center_and_size(config)
    block = box_triangles(center, size)
    camera_half_width = config['camera']['width_m'] / 2
    wedge = prism_triangles(wedge_polygon_yz(config), -camera_half_width, camera_half_width)
    return np.concatenate([block, wedge])


def probe_geometry(config):
    """Return the triangles of probe.stl: the probe box centred at the origin."""
    probe = config['probe']
    return box_triangles((0.0, 0.0, 0.0), (probe['size_x_m'], probe['size_y_m'],
                                           probe['size_z_m']))


def camera_geometry(config):
    """Return the triangles of camera.stl: the box depth x width x height along x, y, z."""
    camera = config['camera']
    return box_triangles((0.0, 0.0, 0.0), (camera['depth_m'], camera['width_m'],
                                           camera['height_m']))


def triangle_normal(triangle):
    """Return the unit normal (b - a) x (c - a) of one triangle, so it follows the winding."""
    normal = np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])
    length = np.linalg.norm(normal)
    if length == 0.0:
        raise ValueError('degenerate triangle with zero area')
    return normal / length


def write_binary_stl(stream, solid_name, triangles):
    """Write the triangles to the open binary stream as one binary STL solid (metres)."""
    # Layout, little-endian: 80-byte header, uint32 triangle count, then per triangle 12 float32
    # (normal, vertex a, vertex b, vertex c) and a uint16 attribute byte count (0).
    header_text = f'binary STL {solid_name}, made by generate_placeholder_meshes.py'
    header = header_text.encode('ascii').ljust(80, b' ')
    # RViz treats a file that starts with "solid" as ASCII, so the header must not.
    assert len(header) == 80 and not header.startswith(b'solid')
    stream.write(header)
    stream.write(struct.pack('<I', len(triangles)))
    for triangle in triangles:
        normal = triangle_normal(triangle)
        stream.write(struct.pack('<12fH', *normal, *np.asarray(triangle).reshape(9), 0))


def generate_meshes(config):
    """Return {file name: STL bytes} for the three meshes. Raises ValueError for bad input."""
    validate_config(config)
    solids = {
        'probe_mount.stl': ('probe_mount', mount_geometry(config)),
        'probe.stl': ('probe', probe_geometry(config)),
        'camera.stl': ('camera', camera_geometry(config)),
    }
    contents = {}
    for file_name, (solid_name, triangles) in solids.items():
        buffer = io.BytesIO()
        write_binary_stl(buffer, solid_name, triangles)
        contents[file_name] = buffer.getvalue()
    return contents


def main(argv=None):
    """Read the YAML, write the three STL files into the output directory."""
    script_directory = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--config', type=Path,
                        default=script_directory.parent / 'config' / 'probe_geometry.yaml',
                        help='probe geometry YAML file')
    parser.add_argument('--output-dir', type=Path,
                        default=script_directory.parent / 'meshes' / 'visual',
                        help='directory that receives the STL files')
    arguments = parser.parse_args(argv)

    try:
        contents = generate_meshes(load_config(arguments.config))
    except ValueError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    for file_name, content in contents.items():
        output_path = arguments.output_dir / file_name
        output_path.write_bytes(content)
        print(f'wrote {output_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
