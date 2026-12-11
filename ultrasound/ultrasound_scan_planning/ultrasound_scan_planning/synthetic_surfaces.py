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
Synthetic surfaces with a known formula, and measurement noise (P3-T1). No ROS in this file.

The synthetic_surface_publisher node stands in for the 3D camera: it publishes points on a
surface whose shape is known exactly. Because the shape has a formula, the error of every later
processing step (surface fitting, normals, scan path) can be measured against the truth.

Every shape is a height field z(x, y), sampled on a regular grid as an overhead camera would see
it. All lengths are metres. All results are in the PHANTOM FRAME: the origin is the middle of the
bottom face of the phantom, z points up, and the axes are parallel to the robot base frame
panda_link0. The node adds the position of the phantom in panda_link0 afterwards.

Normal of a height field z(x, y): the surface is the level set F(x, y, z) = z - z(x, y) = 0, so
the gradient of F points away from the object:  n = (-dz/dx, -dz/dy, 1) / length.
Slope: the angle between the normal and the z axis,  slope = atan(hypot(dz/dx, dz/dy)).
"""

from dataclasses import dataclass
import math

import numpy as np

# The four shapes that sample_surface knows.
SHAPE_PLANE = 'plane'
SHAPE_CYLINDER = 'cylinder'
SHAPE_ELLIPSOID_CAP = 'ellipsoid_cap'
SHAPE_ARCHED_BLOCK = 'arched_block'
SHAPES = (SHAPE_PLANE, SHAPE_CYLINDER, SHAPE_ELLIPSOID_CAP, SHAPE_ARCHED_BLOCK)

# The two directions in which the straight lines of the arch can run.
RIDGE_AXES = ('x', 'y')

# A grid point exactly on the edge of the footprint counts as inside (tolerance in metres), so
# rounding of x = i * spacing cannot remove a whole row of points.
EDGE_TOLERANCE_M = 1e-9


@dataclass(frozen=True)
class SurfaceSettings:
    """
    The size parameters of the four shapes. Frozen: a settings object never changes after creation.

    phantom_size_m: full size (x, y, z) of the block, default the CIRS 057A phantom.
    arch_radius_m: radius of the arched top of the arched_block.
    arch_ridge_axis: 'x' or 'y', the axis along which the straight lines of the arch run.
    cylinder_radius_m, cylinder_length_m: the cylinder lies along y, resting on z = 0.
    max_slope_deg: points where the surface is steeper than this are left out.
    """

    phantom_size_m: tuple = (0.19, 0.26, 0.125)
    arch_radius_m: float = 1.0
    arch_ridge_axis: str = 'x'
    cylinder_radius_m: float = 0.04
    cylinder_length_m: float = 0.25
    max_slope_deg: float = 60.0


def validate_settings(shape, settings, point_spacing_m):
    """Raise ValueError, naming the offending value, if shape, settings or spacing are unusable."""
    if shape not in SHAPES:
        raise ValueError(f"Unknown shape '{shape}', expected one of {SHAPES}")
    if settings.arch_ridge_axis not in RIDGE_AXES:
        raise ValueError(
            f"Unknown arch_ridge_axis '{settings.arch_ridge_axis}', expected 'x' or 'y'")
    if len(settings.phantom_size_m) != 3:
        raise ValueError(
            f'phantom_size_m must have 3 entries (x, y, z), got {tuple(settings.phantom_size_m)}')
    for axis_name, size in zip('xyz', settings.phantom_size_m):
        if not size > 0.0:
            raise ValueError(
                f'phantom_size_m must be greater than 0 in every entry, '
                f'got {size} for {axis_name}')
    for name, value in (('arch_radius_m', settings.arch_radius_m),
                        ('cylinder_radius_m', settings.cylinder_radius_m),
                        ('cylinder_length_m', settings.cylinder_length_m),
                        ('point_spacing_m', point_spacing_m)):
        if not value > 0.0:
            raise ValueError(f'{name} must be greater than 0, got {value}')
    if not 0.0 < settings.max_slope_deg < 90.0:
        raise ValueError(
            f'max_slope_deg must be between 0 and 90 (exclusive), got {settings.max_slope_deg}')
    if shape == SHAPE_ARCHED_BLOCK:
        arched_width = (settings.phantom_size_m[0] if settings.arch_ridge_axis == 'y'
                        else settings.phantom_size_m[1])
        if settings.arch_radius_m < arched_width / 2.0:
            raise ValueError(
                f'arch_radius_m {settings.arch_radius_m} is smaller than half the arched width '
                f'{arched_width / 2.0}; the arch would not fit on the block')


def grid_axis_values(half_width_m, point_spacing_m):
    """
    Return the grid coordinates i * spacing (i an integer) that lie within +-half_width_m.

    The grid always contains 0, so the centre of the shape is a point. A coordinate exactly on
    the edge counts as inside (tolerance EDGE_TOLERANCE_M).
    """
    largest_index = int(math.floor((half_width_m + EDGE_TOLERANCE_M) / point_spacing_m))
    return np.arange(-largest_index, largest_index + 1) * point_spacing_m


def height_field_derivatives(shape, settings, x_values, y_values):
    """
    Return (z, dz/dx, dz/dy) of the shape at the given x and y, three arrays like x_values.

    Every point of x_values and y_values must lie strictly inside the area where the formula is
    defined (the caller masks the rim first, so no division by zero happens here).
    With (sx, sy, sz) = phantom_size_m:

    plane:          z = sz                                     dz/dx = 0,  dz/dy = 0
    arched_block:   z = sz - R + sqrt(R^2 - u^2)               dz/du = -u / sqrt(R^2 - u^2)
                    u = x if the ridge axis is y, u = y if it is x; the derivative along the
                    other axis is 0
    cylinder:       z = r + sqrt(r^2 - x^2)                    dz/dx = -x / sqrt(r^2 - x^2),
                    (along y, lying on z = 0)                  dz/dy = 0
    ellipsoid_cap:  t = 1 - (2x/sx)^2 - (2y/sy)^2,  z = sz * sqrt(t)
                    dt/dx = -8x / sx^2, dt/dy = -8y / sy^2
                    dz/dx = sz * dt/dx / (2 sqrt(t)) = -4 x sz / (sx^2 sqrt(t))
                    dz/dy = -4 y sz / (sy^2 sqrt(t))
    """
    size_x, size_y, size_z = settings.phantom_size_m
    zeros = np.zeros_like(x_values)
    if shape == SHAPE_PLANE:
        return zeros + size_z, zeros, zeros
    if shape == SHAPE_ARCHED_BLOCK:
        radius = settings.arch_radius_m
        along_arch = x_values if settings.arch_ridge_axis == 'y' else y_values
        root = np.sqrt(radius ** 2 - along_arch ** 2)
        height = size_z - radius + root
        slope_along_arch = -along_arch / root
        if settings.arch_ridge_axis == 'y':
            return height, slope_along_arch, zeros
        return height, zeros, slope_along_arch
    if shape == SHAPE_CYLINDER:
        radius = settings.cylinder_radius_m
        root = np.sqrt(radius ** 2 - x_values ** 2)
        return radius + root, -x_values / root, zeros
    # The only shape left is SHAPE_ELLIPSOID_CAP (validate_settings checked the name).
    term_under_root = 1.0 - (2.0 * x_values / size_x) ** 2 - (2.0 * y_values / size_y) ** 2
    root = np.sqrt(term_under_root)
    height = size_z * root
    return (height,
            -4.0 * x_values * size_z / (size_x ** 2 * root),
            -4.0 * y_values * size_z / (size_y ** 2 * root))


def footprint_mask(shape, settings, x_grid, y_grid):
    """
    Return a boolean array: True where the formula of the shape is defined and inside its edge.

    Edges (see the table in the P3-T1 brief): plane and arched_block |x| <= sx/2 and |y| <= sy/2
    (already given by the grid range, so only the arch itself needs a check here); cylinder
    |x| < r; ellipsoid_cap 1 - (2x/sx)^2 - (2y/sy)^2 > 0.
    """
    size_x, size_y, _ = settings.phantom_size_m
    if shape == SHAPE_ARCHED_BLOCK:
        radius = settings.arch_radius_m
        along_arch = x_grid if settings.arch_ridge_axis == 'y' else y_grid
        return radius ** 2 - along_arch ** 2 > 0.0
    if shape == SHAPE_CYLINDER:
        return np.abs(x_grid) < settings.cylinder_radius_m * (1.0 - EDGE_TOLERANCE_M)
    if shape == SHAPE_ELLIPSOID_CAP:
        return 1.0 - (2.0 * x_grid / size_x) ** 2 - (2.0 * y_grid / size_y) ** 2 > 0.0
    return np.ones(x_grid.shape, dtype=bool)


def grid_half_widths(shape, settings):
    """Return (half width in x, half width in y) of the area the grid has to cover."""
    size_x, size_y, _ = settings.phantom_size_m
    if shape == SHAPE_CYLINDER:
        return settings.cylinder_radius_m, settings.cylinder_length_m / 2.0
    return size_x / 2.0, size_y / 2.0


def sample_surface(shape, settings, point_spacing_m):
    """
    Return (points, normals) of a noise-free surface, both (N, 3) float64, in the phantom frame.

    The points lie on a regular grid in x and y (x = i * spacing, y = j * spacing, i and j
    integers) seen from above, with z from the formula of the shape. The normals have length 1
    and point away from the object (always z > 0). Points where the slope exceeds
    settings.max_slope_deg are left out. The order is the same every time (x slowest, y fastest).
    Raises ValueError for unusable settings, or if no point is left.
    """
    validate_settings(shape, settings, point_spacing_m)

    half_width_x, half_width_y = grid_half_widths(shape, settings)
    x_axis = grid_axis_values(half_width_x, point_spacing_m)
    y_axis = grid_axis_values(half_width_y, point_spacing_m)
    x_grid, y_grid = np.meshgrid(x_axis, y_axis, indexing='ij')

    # Mask the rim first: the derivatives divide by sqrt(...), which is 0 on the rim.
    inside = footprint_mask(shape, settings, x_grid, y_grid)
    x_inside = x_grid[inside]
    y_inside = y_grid[inside]
    z_inside, slope_x, slope_y = height_field_derivatives(shape, settings, x_inside, y_inside)

    # Steep parts are badly visible for an overhead camera: drop them.
    slope_angle_deg = np.degrees(np.arctan(np.hypot(slope_x, slope_y)))
    keep = slope_angle_deg <= settings.max_slope_deg
    if not np.any(keep):
        raise ValueError(
            f"No points left for shape '{shape}' with point_spacing_m {point_spacing_m} and "
            f'max_slope_deg {settings.max_slope_deg}')

    points = np.column_stack([x_inside[keep], y_inside[keep], z_inside[keep]])
    # n = (-dz/dx, -dz/dy, 1) / length
    normals = np.column_stack([-slope_x[keep], -slope_y[keep], np.ones(int(keep.sum()))])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return points, normals


def add_gaussian_noise(points, noise_std_m, random_seed):
    """
    Return a new array: points plus independent normal noise on x, y and z (std in metres).

    The noise comes from numpy.random.default_rng(random_seed), so the same seed gives the same
    noise. A standard deviation of 0 returns equal values. The input array is not modified.
    Raises ValueError for a negative standard deviation.
    """
    if noise_std_m < 0.0:
        raise ValueError(f'noise_std_m must not be negative, got {noise_std_m}')
    random_generator = np.random.default_rng(random_seed)
    noise = random_generator.normal(loc=0.0, scale=noise_std_m, size=np.shape(points))
    return np.asarray(points, dtype=np.float64) + noise
