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
Tests of synthetic_surfaces.py (P3-T1): shapes, normals, slope limit, noise and bad input.

Each shape is checked against its own implicit equation (distance to the axis, ellipsoid
equation), which is a different way to write the formula than the height field z(x, y) that the
code uses. The normals are also checked against finite differences of the sampled heights. All
lengths are metres.
"""

import math

import numpy as np
import pytest
from ultrasound_scan_planning import synthetic_surfaces
from ultrasound_scan_planning.synthetic_surfaces import (
    add_gaussian_noise, sample_surface, SHAPES, SurfaceSettings)

SPACING_M = 0.002
SETTINGS = SurfaceSettings()
SIZE_X, SIZE_Y, SIZE_Z = SETTINGS.phantom_size_m


@pytest.fixture(scope='module')
def samples():
    """Return {shape: (points, normals)} for the default settings and 2 mm spacing."""
    return {shape: sample_surface(shape, SETTINGS, SPACING_M) for shape in SHAPES}


def expected_top_height(shape):
    """Return the height of the highest point: the block height, or 2r for the cylinder."""
    if shape == 'cylinder':
        return 2.0 * SETTINGS.cylinder_radius_m
    return SIZE_Z


def grid_index(points):
    """Return the integer grid indices (i, j) of x = i * spacing and y = j * spacing."""
    return np.rint(points[:, :2] / SPACING_M).astype(int)


@pytest.mark.parametrize('shape', SHAPES)
def test_common_properties(samples, shape):
    """All shapes: many points, unit normals pointing up, slope limit, centre point, top height."""
    points, normals = samples[shape]
    assert len(points) > 1000
    assert points.shape == normals.shape == (len(points), 3)
    assert points.dtype == np.float64 and normals.dtype == np.float64
    assert np.abs(np.linalg.norm(normals, axis=1) - 1.0).max() < 1e-12
    assert normals[:, 2].min() > 0.0
    # Angle between the normal and the z axis is the slope: cos(slope) = n_z.
    slope_deg = np.degrees(np.arccos(np.clip(normals[:, 2], -1.0, 1.0)))
    assert slope_deg.max() <= SETTINGS.max_slope_deg + 1e-9
    # The grid always contains x = y = 0.
    centre = (points[:, 0] == 0.0) & (points[:, 1] == 0.0)
    assert centre.sum() == 1
    assert points[:, 2].max() == pytest.approx(expected_top_height(shape), abs=1e-12)
    assert points[centre][0, 2] == pytest.approx(expected_top_height(shape), abs=1e-12)


@pytest.mark.parametrize('shape', SHAPES)
def test_order_is_the_same_every_time(samples, shape):
    """Sampling twice gives identical arrays in identical order."""
    points, normals = sample_surface(shape, SETTINGS, SPACING_M)
    assert np.array_equal(points, samples[shape][0])
    assert np.array_equal(normals, samples[shape][1])


def test_plane(samples):
    """Plane: every normal is (0, 0, 1), neighbours on the grid are one spacing apart."""
    points, normals = samples['plane']
    assert np.array_equal(normals, np.tile([0.0, 0.0, 1.0], (len(points), 1)))
    assert np.all(points[:, 2] == SIZE_Z)
    # Footprint: |x| <= sx/2 and |y| <= sy/2, and the grid reaches the last multiple inside.
    assert np.abs(points[:, 0]).max() == pytest.approx(0.094, abs=1e-12)
    assert np.abs(points[:, 1]).max() == pytest.approx(0.13, abs=1e-12)
    # Distance between sorted neighbours along y (same x) and along x (same y).
    by_column = points[np.lexsort((points[:, 1], points[:, 0]))]
    same_column = by_column[1:, 0] == by_column[:-1, 0]
    assert np.allclose(np.diff(by_column[:, 1])[same_column], SPACING_M, rtol=0.0, atol=1e-15)
    by_row = points[np.lexsort((points[:, 0], points[:, 1]))]
    same_row = by_row[1:, 1] == by_row[:-1, 1]
    assert np.allclose(np.diff(by_row[:, 0])[same_row], SPACING_M, rtol=0.0, atol=1e-15)


def test_cylinder(samples):
    """Cylinder: distance to its axis is r, normals point radially away from the axis."""
    points, normals = samples['cylinder']
    radius = SETTINGS.cylinder_radius_m
    # The axis runs along y at x = 0, z = r. Distance of a point to it: hypot(x, z - r).
    from_axis = np.column_stack([points[:, 0], np.zeros(len(points)), points[:, 2] - radius])
    assert np.abs(np.linalg.norm(from_axis, axis=1) - radius).max() < 1e-9
    # Radial unit vector = (point - nearest axis point) / r, and the normal must equal it.
    assert np.abs(normals - from_axis / radius).max() < 1e-9
    assert np.abs(points[:, 1]).max() <= SETTINGS.cylinder_length_m / 2 + 1e-9
    assert np.abs(points[:, 0]).max() < radius


def test_ellipsoid_cap(samples):
    """Ellipsoid: the implicit equation is 1, the normals are parallel to its gradient."""
    points, normals = samples['ellipsoid_cap']
    semi_axes = np.array([SIZE_X / 2, SIZE_Y / 2, SIZE_Z])
    # (x/a)^2 + (y/b)^2 + (z/c)^2 = 1 with a = sx/2, b = sy/2, c = sz.
    equation = np.sum((points / semi_axes) ** 2, axis=1)
    assert np.abs(equation - 1.0).max() < 1e-9
    # The gradient of the equation is 2 * (x/a^2, y/b^2, z/c^2); the normal is its direction.
    gradient = points / semi_axes ** 2
    gradient /= np.linalg.norm(gradient, axis=1, keepdims=True)
    assert np.abs(normals - gradient).max() < 1e-9


def test_arched_block_default_ridge_x(samples):
    """Default arch (ridge axis x, arch across y): distance to the arch axis is R, edge 8.5 mm."""
    assert SETTINGS.arch_ridge_axis == 'x'
    points, normals = samples['arched_block']
    radius = SETTINGS.arch_radius_m
    # The arch axis runs along x at y = 0, z = sz - R.
    from_axis = np.column_stack([np.zeros(len(points)), points[:, 1],
                                 points[:, 2] - (SIZE_Z - radius)])
    assert np.abs(np.linalg.norm(from_axis, axis=1) - radius).max() < 1e-9
    assert np.abs(normals - from_axis / radius).max() < 1e-9
    # Edge drop across y: R - sqrt(R^2 - (w/2)^2) with w = sy; the grid reaches y = 0.13 exactly.
    edge_y = np.abs(points[:, 1]).max()
    assert edge_y == pytest.approx(SIZE_Y / 2, abs=1e-12)
    edge_points = points[np.abs(points[:, 1]) == edge_y]
    drop = SIZE_Z - edge_points[:, 2]
    assert np.allclose(drop, radius - math.sqrt(radius ** 2 - edge_y ** 2), atol=1e-12)
    assert drop[0] == pytest.approx(0.0085, abs=1e-4)  # about 8.5 mm
    # Straight along x: the height does not depend on x.
    middle_row = points[points[:, 1] == 0.0]
    assert np.all(middle_row[:, 2] == middle_row[0, 2])


def test_arched_block_ridge_y():
    """Ridge axis y (arch across x): another surface; the edge is 4.5 mm below the top."""
    points_ridge_x, _ = sample_surface('arched_block', SETTINGS, SPACING_M)
    settings_y = SurfaceSettings(arch_ridge_axis='y')
    points_ridge_y, normals_ridge_y = sample_surface('arched_block', settings_y, SPACING_M)
    assert points_ridge_y.shape == points_ridge_x.shape
    assert not np.allclose(points_ridge_y[:, 2], points_ridge_x[:, 2])
    radius = settings_y.arch_radius_m
    # The arch axis runs along y at x = 0, z = sz - R.
    from_axis = np.column_stack([points_ridge_y[:, 0], np.zeros(len(points_ridge_y)),
                                 points_ridge_y[:, 2] - (SIZE_Z - radius)])
    assert np.abs(np.linalg.norm(from_axis, axis=1) - radius).max() < 1e-9
    assert np.abs(normals_ridge_y - from_axis / radius).max() < 1e-9
    # Edge drop across x: R - sqrt(R^2 - (w/2)^2) with w = sx; at the last grid column 0.094.
    edge_x = np.abs(points_ridge_y[:, 0]).max()
    edge_points = points_ridge_y[np.abs(points_ridge_y[:, 0]) == edge_x]
    drop = SIZE_Z - edge_points[:, 2]
    assert np.allclose(drop, radius - math.sqrt(radius ** 2 - edge_x ** 2), atol=1e-12)
    # With the exact half width 0.095 the drop is 4.523 mm ("4.5 mm across x").
    assert radius - math.sqrt(radius ** 2 - (SIZE_X / 2) ** 2) == pytest.approx(0.0045, abs=1e-4)
    # Straight along y: the height does not depend on y.
    middle_column = points_ridge_y[points_ridge_y[:, 0] == 0.0]
    assert np.all(middle_column[:, 2] == middle_column[0, 2])


@pytest.mark.parametrize('shape', SHAPES)
def test_normals_agree_with_finite_differences(samples, shape):
    """Normals equal (-dz/dx, -dz/dy, 1) from central differences, within 1 degree."""
    points, normals = samples[shape]
    height_at = {(i, j): z for (i, j), z in zip(map(tuple, grid_index(points)), points[:, 2])}
    checked = 0
    for (i, j), normal in zip(map(tuple, grid_index(points)), normals):
        # Only points that have all points of a 7 x 7 block around them, so at least 3 grid
        # steps inside the sampled region (the derivative formula needs both neighbours).
        if not all((i + di, j + dj) in height_at
                   for di in range(-3, 4) for dj in range(-3, 4)):
            continue
        # Central difference: dz/dx ~ (z(x + s) - z(x - s)) / (2 s).
        slope_x = (height_at[(i + 1, j)] - height_at[(i - 1, j)]) / (2 * SPACING_M)
        slope_y = (height_at[(i, j + 1)] - height_at[(i, j - 1)]) / (2 * SPACING_M)
        numeric_normal = np.array([-slope_x, -slope_y, 1.0])
        numeric_normal /= np.linalg.norm(numeric_normal)
        angle_deg = math.degrees(math.acos(min(1.0, float(np.dot(normal, numeric_normal)))))
        assert angle_deg < 1.0, f'{shape} point {(i, j)}: {angle_deg} degrees'
        checked += 1
    assert checked > 100


def test_noise_statistics():
    """Noise: std of each axis within 5 % of 1 mm, mean below 0.1 mm."""
    points = np.zeros((20000, 3))
    noisy = add_gaussian_noise(points, 0.001, 0)
    assert noisy.shape == points.shape
    for axis in range(3):
        assert noisy[:, axis].std() == pytest.approx(0.001, rel=0.05)
        assert abs(noisy[:, axis].mean()) < 1e-4
    # The three axes get independent noise, not the same number three times.
    assert not np.allclose(noisy[:, 0], noisy[:, 1])


def test_noise_seed_and_input():
    """Same seed gives equal noise, another seed another; the input array is not modified."""
    points = np.random.default_rng(1).normal(size=(100, 3))
    original = points.copy()
    first = add_gaussian_noise(points, 0.001, 5)
    assert np.array_equal(first, add_gaussian_noise(points, 0.001, 5))
    assert not np.array_equal(first, add_gaussian_noise(points, 0.001, 6))
    assert np.array_equal(points, original)
    assert first is not points


def test_noise_of_zero_changes_nothing():
    """A standard deviation of 0 returns equal values, in a new array."""
    points = np.random.default_rng(2).normal(size=(50, 3))
    result = add_gaussian_noise(points, 0.0, 3)
    assert np.array_equal(result, points)
    assert result is not points


def test_negative_noise_is_refused():
    """A negative standard deviation raises a ValueError naming the parameter."""
    with pytest.raises(ValueError, match='noise_std_m'):
        add_gaussian_noise(np.zeros((3, 3)), -0.001, 0)


@pytest.mark.parametrize('shape, settings, spacing, message', [
    ('sphere', SETTINGS, SPACING_M, 'sphere'),
    ('plane', SurfaceSettings(arch_ridge_axis='z'), SPACING_M, 'arch_ridge_axis'),
    ('plane', SurfaceSettings(phantom_size_m=(0.19, 0.0, 0.125)), SPACING_M, 'phantom_size_m'),
    ('plane', SurfaceSettings(phantom_size_m=(0.19, 0.26, -0.1)), SPACING_M, 'phantom_size_m'),
    ('plane', SurfaceSettings(phantom_size_m=(0.19, 0.26)), SPACING_M, 'phantom_size_m'),
    ('arched_block', SurfaceSettings(arch_radius_m=0.0), SPACING_M, 'arch_radius_m'),
    ('cylinder', SurfaceSettings(cylinder_radius_m=-0.04), SPACING_M, 'cylinder_radius_m'),
    ('cylinder', SurfaceSettings(cylinder_length_m=0.0), SPACING_M, 'cylinder_length_m'),
    ('plane', SETTINGS, 0.0, 'point_spacing_m'),
    ('plane', SETTINGS, -0.002, 'point_spacing_m'),
    # Half the arched width is 0.095 m for ridge axis y (arch across x) and 0.13 m for ridge x.
    ('arched_block', SurfaceSettings(arch_radius_m=0.05, arch_ridge_axis='y'), SPACING_M,
     'smaller than half'),
    ('arched_block', SurfaceSettings(arch_radius_m=0.1, arch_ridge_axis='x'), SPACING_M,
     'smaller than half'),
    ('plane', SurfaceSettings(max_slope_deg=0.0), SPACING_M, 'max_slope_deg'),
    ('plane', SurfaceSettings(max_slope_deg=90.0), SPACING_M, 'max_slope_deg'),
    ('plane', SurfaceSettings(max_slope_deg=-5.0), SPACING_M, 'max_slope_deg'),
])
def test_bad_input_raises_value_error(shape, settings, spacing, message):
    """Every unusable input raises a ValueError whose message names the problem."""
    with pytest.raises(ValueError, match=message):
        sample_surface(shape, settings, spacing)


def test_arch_radius_equal_to_half_width_is_allowed():
    """An arch radius exactly half the arched width fits (the rim is left out by the mask)."""
    # Default ridge axis x: the arch spans y, so half the arched width is SIZE_Y / 2. Also check
    # ridge axis y, where it is SIZE_X / 2.
    for settings in (SurfaceSettings(arch_radius_m=SIZE_Y / 2),
                     SurfaceSettings(arch_radius_m=SIZE_X / 2, arch_ridge_axis='y')):
        points, _ = sample_surface('arched_block', settings, SPACING_M)
        assert len(points) > 1000


def test_no_points_left_raises_value_error(monkeypatch):
    """If the slope limit removes every point, a ValueError says so."""
    # With valid settings the centre of every shape has slope 0 and is always kept, so the empty
    # case cannot happen by choosing parameters. The check is a safety net; to reach it, the
    # height field is replaced by one that is steeper than 89 degrees everywhere.
    def vertical_wall(shape, settings, x_values, y_values):
        """Return height 0 and a slope dz/dx of 1000 (89.94 degrees) at every point."""
        return np.zeros_like(x_values), np.full_like(x_values, 1000.0), np.zeros_like(x_values)

    monkeypatch.setattr(synthetic_surfaces, 'height_field_derivatives', vertical_wall)
    with pytest.raises(ValueError, match='No points left'):
        sample_surface('plane', SETTINGS, SPACING_M)
