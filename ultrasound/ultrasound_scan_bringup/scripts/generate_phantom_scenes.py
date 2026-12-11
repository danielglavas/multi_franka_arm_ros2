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
Generate the MuJoCo scenes that show the synthetic phantom (P3-T1), one scene per shape.

The node synthetic_surface_publisher publishes a point cloud of a known shape. This script writes
scene_phantom_<shape>.xml: the probe scene (scene_probe.xml) plus a phantom of the same shape at
the same place, so the cloud in RViz and the phantom in MuJoCo can be compared. Both read the
numbers from config/synthetic_surface.yaml.

The formulas here (MuJoCo box, cylinder, ellipsoid and a mesh of the arch) are written
independently of ultrasound_scan_planning/synthetic_surfaces.py on purpose: test_phantom_scenes.py
casts rays at the MuJoCo phantom and compares them with the formulas of the cloud, which only
tells something if the two are separate.

Usage: generate_phantom_scenes.py --config synthetic_surface.yaml --scene scene_probe.xml
                                  --panda-model panda_probe.xml --output-dir DIR

Why the phantom is a child of its own body with the pose of panda_link0: in MuJoCo the body
panda_link0 is turned by 180 degrees about z against the world (quat="0 0 0 1"). The cloud is in
the frame panda_link0, so the phantom body gets the same pos and quat as panda_link0, and the
geom inside it is placed in panda_link0 coordinates, as base_center_m of the YAML is.

Contact with the phantom is switched off on purpose (contype="0" conaffinity="0"): the phantom
is display only. Contact scanning is Phase 8 of the plan, and a phantom that the probe could
push against would change the simulation without a controller that expects it.
"""

import argparse
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ElementTree

import yaml

SHAPES = ('plane', 'cylinder', 'ellipsoid_cap', 'arched_block')
YAML_TOP_KEY = 'synthetic_surface_publisher'
REQUIRED_KEYS = ('base_center_m', 'phantom_size_m', 'arch_radius_m', 'arch_ridge_axis',
                 'cylinder_radius_m', 'cylinder_length_m')
PHANTOM_NAME = 'phantom'
ARCH_MESH_NAME = 'phantom_arched_block'
# Points across the arch at each end of the block. The number is EVEN on purpose: with an odd
# number one station would lie exactly on u = 0, so a mesh edge would run along the middle line
# of the arch, and the grid points of the cloud (which always include u = 0) would send rays
# exactly along that edge, where MuJoCo's ray can slip between two triangles. With an even number
# the two middle stations are symmetric about u = 0 and the middle line lies inside a flat facet.
ARCH_STATION_COUNT = 20
SKIN_COLOR = '0.93 0.76 0.65 1'  # light skin tone, red green blue alpha
BODY_WITH_ROBOT_POSE = 'panda_link0'


def format_numbers(values):
    """Return the numbers as one space-separated string with full float precision (repr)."""
    return ' '.join(repr(float(value)) for value in values)


def load_parameters(config_path):
    """Return the ros__parameters dict of the node from the YAML. Raises ValueError."""
    try:
        with open(config_path, encoding='utf-8') as config_file:
            config = yaml.safe_load(config_file)
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'cannot read {config_path}: {error}') from None
    try:
        parameters = config[YAML_TOP_KEY]['ros__parameters']
    except (KeyError, TypeError):
        raise ValueError(
            f'{config_path} has no {YAML_TOP_KEY}: ros__parameters: section') from None
    for key in REQUIRED_KEYS:
        if key not in parameters:
            raise ValueError(f'{config_path} has no parameter {key}')
    return parameters


def validated_phantom_geometry(parameters):
    """
    Return the YAML values as floats: (base_center, size, arch_radius, ridge_axis, r, length).

    Raises ValueError if a vector does not have 3 entries, a size is not above 0, the ridge axis
    is not x or y, or the arch radius is smaller than half the arched width.
    """
    base_center = [float(value) for value in parameters['base_center_m']]
    size = [float(value) for value in parameters['phantom_size_m']]
    if len(base_center) != 3:
        raise ValueError(f'base_center_m must have 3 entries, got {base_center}')
    if len(size) != 3:
        raise ValueError(f'phantom_size_m must have 3 entries, got {size}')
    arch_radius = float(parameters['arch_radius_m'])
    cylinder_radius = float(parameters['cylinder_radius_m'])
    cylinder_length = float(parameters['cylinder_length_m'])
    ridge_axis = parameters['arch_ridge_axis']
    for name, value in (('phantom_size_m', min(size)), ('arch_radius_m', arch_radius),
                        ('cylinder_radius_m', cylinder_radius),
                        ('cylinder_length_m', cylinder_length)):
        if not value > 0.0:
            raise ValueError(f'{name} must be greater than 0, got {value}')
    if ridge_axis not in ('x', 'y'):
        raise ValueError(f"arch_ridge_axis must be 'x' or 'y', got '{ridge_axis}'")
    arched_width = size[0] if ridge_axis == 'y' else size[1]
    if arch_radius < arched_width / 2.0:
        raise ValueError(
            f'arch_radius_m {arch_radius} is smaller than half the arched width '
            f'{arched_width / 2.0}')
    return base_center, size, arch_radius, ridge_axis, cylinder_radius, cylinder_length


def parse_xml_file(path):
    """Return the root element of an XML file. Raises ValueError if it cannot be read."""
    try:
        return ElementTree.parse(path).getroot()
    except (ElementTree.ParseError, OSError) as error:
        raise ValueError(f'cannot read {path}: {error}') from None


def robot_base_pose_attributes(panda_root):
    """
    Return the pos and quat attributes of the body panda_link0 as a dict.

    The body must be a direct child of <worldbody>. Raises ValueError if it is not there.
    """
    worldbody = panda_root.find('worldbody')
    if worldbody is not None:
        for body in worldbody.findall('body'):
            if body.get('name') == BODY_WITH_ROBOT_POSE:
                return {name: body.get(name) for name in ('pos', 'quat')
                        if body.get(name) is not None}
    raise ValueError(f'the panda model has no body {BODY_WITH_ROBOT_POSE} directly in <worldbody>')


def arched_block_corner_points(size, arch_radius, ridge_axis):
    """
    Return the corner points of the arched block as one flat list of numbers (phantom coordinates).

    The top is the arc z = sz - R + sqrt(R^2 - u^2), u = x for ridge axis y and u = y for ridge
    axis x. It is given by ARCH_STATION_COUNT equally spaced stations u_k across the block, at
    both ends along the straight direction. The 4 bottom corners complete the block. MuJoCo
    takes the convex hull of the points, which is the block because an arch curving down is
    convex.
    """
    size_x, size_y, size_z = size
    arched_width = size_x if ridge_axis == 'y' else size_y
    straight_half_length = size_y / 2.0 if ridge_axis == 'y' else size_x / 2.0
    points = []
    for station in range(ARCH_STATION_COUNT):
        across = -arched_width / 2.0 + station * arched_width / (ARCH_STATION_COUNT - 1)
        height = size_z - arch_radius + math.sqrt(arch_radius ** 2 - across ** 2)
        for end in (-straight_half_length, straight_half_length):
            points.append((across, end, height) if ridge_axis == 'y' else (end, across, height))
    for corner_x in (-size_x / 2.0, size_x / 2.0):
        for corner_y in (-size_y / 2.0, size_y / 2.0):
            points.append((corner_x, corner_y, 0.0))
    return [value for point in points for value in point]


def build_phantom_geom(shape, geometry):
    """
    Return (geom element, mesh element or None) of the phantom for one shape.

    MuJoCo sizes are HALF lengths. The geom is in panda_link0 coordinates, at base_center_m.
    Display only: contype and conaffinity 0 (no contact, see the module docstring).
    """
    base_center, size, arch_radius, ridge_axis, cylinder_radius, cylinder_length = geometry
    size_x, size_y, size_z = size
    center_x, center_y, center_z = base_center
    attributes = {'name': PHANTOM_NAME, 'contype': '0', 'conaffinity': '0', 'rgba': SKIN_COLOR}
    mesh = None
    if shape == 'plane':
        # Box of the full block, its centre half a height above the base centre.
        attributes.update(type='box', size=format_numbers([size_x / 2, size_y / 2, size_z / 2]),
                          pos=format_numbers([center_x, center_y, center_z + size_z / 2]))
    elif shape == 'cylinder':
        # MuJoCo cylinders stand along their local z axis. Turn by 90 degrees about x so the
        # axis lies along y: quaternion (cos 45, sin 45, 0, 0). The axis is one radius above
        # the base, so the cylinder rests on z = 0.
        quarter_turn = math.sqrt(0.5)
        attributes.update(type='cylinder',
                          size=format_numbers([cylinder_radius, cylinder_length / 2]),
                          pos=format_numbers([center_x, center_y, center_z + cylinder_radius]),
                          quat=format_numbers([quarter_turn, quarter_turn, 0.0, 0.0]))
    elif shape == 'ellipsoid_cap':
        # A whole ellipsoid centred on the bottom face; its lower half is under the floor.
        attributes.update(type='ellipsoid', size=format_numbers([size_x / 2, size_y / 2, size_z]),
                          pos=format_numbers([center_x, center_y, center_z]))
    elif shape == 'arched_block':
        mesh = ElementTree.Element('mesh', {
            'name': ARCH_MESH_NAME,
            'vertex': format_numbers(arched_block_corner_points(size, arch_radius, ridge_axis))})
        attributes.update(type='mesh', mesh=ARCH_MESH_NAME,
                          pos=format_numbers([center_x, center_y, center_z]))
    else:
        raise ValueError(f"unknown shape '{shape}'")
    return ElementTree.Element('geom', attributes), mesh


def scene_with_phantom(scene_root, panda_model_path, base_pose, shape, geometry):
    """
    Return a new scene tree: the probe scene including the absolute panda model, plus the phantom.

    scene_root is not changed (the same parsed scene is used for every shape). Raises ValueError
    if the scene has no <include> of the panda model or no <worldbody>.
    """
    scene = ElementTree.fromstring(ElementTree.tostring(scene_root))
    for include in scene.iter('include'):
        if include.get('file') == panda_model_path.name:
            # The scene lies in another folder than panda_probe.xml, so the include needs the
            # absolute path (MuJoCo accepts it).
            include.set('file', str(panda_model_path))
            break
    else:
        raise ValueError(f'the scene has no <include file="{panda_model_path.name}"/>')
    worldbody = scene.find('worldbody')
    if worldbody is None:
        raise ValueError('the scene has no <worldbody>')

    geom, mesh = build_phantom_geom(shape, geometry)
    if mesh is not None:
        asset = scene.find('asset')
        if asset is None:
            asset = ElementTree.SubElement(scene, 'asset')
        asset.append(mesh)
    worldbody.append(ElementTree.Comment(
        ' phantom: display only (contype 0, conaffinity 0). Contact is Phase 8. '))
    phantom_body = ElementTree.SubElement(worldbody, 'body', {'name': PHANTOM_NAME, **base_pose})
    phantom_body.append(geom)
    return scene


def write_scene_file(output_path, root, header_comment):
    """Write root as indented UTF-8 XML, preceded by the header comment line."""
    ElementTree.indent(root)
    text = f'<!-- {header_comment} -->\n' + ElementTree.tostring(root, encoding='unicode') + '\n'
    Path(output_path).write_text(text, encoding='utf-8')


def main(argv=None):
    """Read the YAML and the probe scene, write one scene per shape. Return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('--config', type=Path, required=True, help='synthetic_surface.yaml')
    parser.add_argument('--scene', type=Path, required=True, help='scene_probe.xml')
    parser.add_argument('--panda-model', type=Path, required=True, help='panda_probe.xml')
    parser.add_argument('--output-dir', type=Path, required=True,
                        help='directory that receives scene_phantom_<shape>.xml')
    arguments = parser.parse_args(argv)

    # Build every scene in memory first, so an error leaves no half-written output.
    try:
        geometry = validated_phantom_geometry(load_parameters(arguments.config))
        panda_model_path = arguments.panda_model.resolve()
        base_pose = robot_base_pose_attributes(parse_xml_file(panda_model_path))
        scene_root = parse_xml_file(arguments.scene)
        scenes = {shape: scene_with_phantom(scene_root, panda_model_path, base_pose, shape,
                                            geometry)
                  for shape in SHAPES}
    except ValueError as error:
        print(f'error: {error}', file=sys.stderr)
        return 1

    # Only file names are written into the comment, so the same inputs always give the same file.
    header_comment = (f'generated by generate_phantom_scenes.py from {arguments.scene.name}, '
                      f'{arguments.panda_model.name} and {arguments.config.name}, do not edit')
    arguments.output_dir.mkdir(parents=True, exist_ok=True)
    for shape, scene in scenes.items():
        output_path = arguments.output_dir / f'scene_phantom_{shape}.xml'
        write_scene_file(output_path, scene, header_comment)
        print(f'wrote {output_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
