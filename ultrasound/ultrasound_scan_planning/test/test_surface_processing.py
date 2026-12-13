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
Tests of surface_processing.py (P3-T2): normals, smoothing, crop, thinning and bad input.

The library call is tested against the four synthetic shapes of synthetic_surfaces.py, whose
height z(x, y) and normal are known exactly. The shapes are placed at (0.5, 0, 0) in the base
frame, as the synthetic_surface_publisher does, and every result point is compared with the
formula at its own x and y. All lengths are metres.
"""

import dataclasses
import functools

import numpy as np
import pytest
from ultrasound_scan_planning.surface_processing import (
    move_points_onto_local_planes, process_surface_cloud, SurfaceProcessingSettings)
from ultrasound_scan_planning.synthetic_surfaces import (
    add_gaussian_noise, height_field_derivatives, sample_surface, SHAPES, SurfaceSettings)

SURFACE_SETTINGS = SurfaceSettings()
PROCESSING_SETTINGS = SurfaceProcessingSettings()
PHANTOM_BASE_M = np.array([0.5, 0.0, 0.0])
SPACING_M = 0.002
NOISE_STD_M = 0.001
SEEDS = (0, 1, 2)
# "Inside": further from the edge of the sampled region than this (6 grid steps of 2 mm).
EDGE_DISTANCE_STEPS = 6
PLANE_HEIGHT_M = SURFACE_SETTINGS.phantom_size_m[2]


def make_noisy_cloud(shape, seed):
    """Return the synthetic cloud of a shape in the base frame, with 1 mm noise."""
    points, _ = sample_surface(shape, SURFACE_SETTINGS, SPACING_M)
    return add_gaussian_noise(points, NOISE_STD_M, seed) + PHANTOM_BASE_M


@functools.lru_cache(maxsize=None)
def process_shape(shape, seed):
    """Return (cloud, surface_points, surface_normals) for a noisy shape; cached, do not modify."""
    cloud = make_noisy_cloud(shape, seed)
    surface_points, surface_normals = process_surface_cloud(cloud, PROCESSING_SETTINGS)
    return cloud, surface_points, surface_normals


def true_height_and_normals(shape, points):
    """Return the true surface height and unit normals at the x and y of the points."""
    height, slope_x, slope_y = height_field_derivatives(
        shape, SURFACE_SETTINGS, points[:, 0] - PHANTOM_BASE_M[0], points[:, 1])
    normals = np.column_stack([-slope_x, -slope_y, np.ones(len(points))])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return height, normals


def distance_to_surface(shape, points):
    """
    Return the distance of each point to the true surface, to first order.

    The vertical gap to the height field is turned into the perpendicular distance by the
    z component of the true normal: distance = |z - z_true| * cos(slope).
    """
    height, normals = true_height_and_normals(shape, points)
    return np.abs(points[:, 2] - height) * normals[:, 2]


def angle_to_true_normal_deg(shape, points, normals):
    """Return the angle in degrees between each given normal and the true normal."""
    _, true_normals = true_height_and_normals(shape, points)
    cosine = np.clip(np.sum(normals * true_normals, axis=1), -1.0, 1.0)
    return np.degrees(np.arccos(cosine))


def is_inside_mask(shape, points):
    """
    Return a boolean array: True for points more than 12 mm from the edge of the sampled region.

    The noise-free sample lies on a 2 mm grid. A point is inside if every grid position within
    EDGE_DISTANCE_STEPS + 1 steps (a square block, so a little more than 12 mm) of its nearest
    grid position is part of the noise-free sample.
    """
    sample_points, _ = sample_surface(shape, SURFACE_SETTINGS, SPACING_M)
    margin = EDGE_DISTANCE_STEPS + 1
    sample_indices = np.rint(sample_points[:, :2] / SPACING_M).astype(int)
    lowest = sample_indices.min(axis=0) - margin
    sampled = np.zeros(sample_indices.max(axis=0) - lowest + margin + 1, dtype=bool)
    sampled[tuple((sample_indices - lowest).T)] = True
    inside_grid = np.zeros_like(sampled)
    inside_grid[margin:-margin, margin:-margin] = True
    for shift_x in range(-margin, margin + 1):
        for shift_y in range(-margin, margin + 1):
            shifted = np.roll(sampled, (shift_x, shift_y), axis=(0, 1))
            inside_grid &= shifted
    point_indices = np.rint((points[:, :2] - PHANTOM_BASE_M[:2]) / SPACING_M).astype(int)
    return inside_grid[tuple((point_indices - lowest).T)]


@pytest.mark.parametrize('seed', SEEDS)
@pytest.mark.parametrize('shape', SHAPES)
def test_accuracy_on_all_shapes(shape, seed):
    """Noisy shapes: small normal error, points on the surface, unit normals pointing outward."""
    _, surface_points, surface_normals = process_shape(shape, seed)
    assert surface_points.shape == surface_normals.shape == (len(surface_points), 3)
    assert surface_points.dtype == np.float64 and surface_normals.dtype == np.float64
    assert len(surface_points) > 1000

    angle_deg = angle_to_true_normal_deg(shape, surface_points, surface_normals)
    assert angle_deg.mean() < 3.0
    # "Points out of the object": on the same side as the true outward normal.
    _, true_normals = true_height_and_normals(shape, surface_points)
    assert np.all(np.sum(surface_normals * true_normals, axis=1) > 0.0)
    assert np.abs(np.linalg.norm(surface_normals, axis=1) - 1.0).max() < 1e-9

    inside = is_inside_mask(shape, surface_points)
    assert inside.sum() > 100
    assert angle_deg[inside].max() < 6.0
    assert distance_to_surface(shape, surface_points[inside]).max() < 0.001


def test_plane_without_noise_is_exact():
    """A noise-free plane gives normals (0, 0, 1) and points on the plane, within 1e-6."""
    points, _ = sample_surface('plane', SURFACE_SETTINGS, SPACING_M)
    surface_points, surface_normals = process_surface_cloud(
        points + PHANTOM_BASE_M, PROCESSING_SETTINGS)
    assert len(surface_points) > 1000
    assert np.abs(surface_normals - np.array([0.0, 0.0, 1.0])).max() < 1e-6
    assert np.abs(surface_points[:, 2] - PLANE_HEIGHT_M).max() < 1e-6


def make_wall_cloud():
    """Return a noise-free vertical wall at x = 0.5 (y from -0.1 to 0.1, z from 0.05 to 0.2)."""
    y_values = np.arange(-50, 51) * SPACING_M
    z_values = np.arange(25, 101) * SPACING_M
    y_grid, z_grid = np.meshgrid(y_values, z_values, indexing='ij')
    return np.column_stack([np.full(y_grid.size, 0.5), y_grid.ravel(), z_grid.ravel()])


@pytest.mark.parametrize('viewpoint, expected_normal', [
    ((0.9, 0.0, 0.125), (1.0, 0.0, 0.0)),
    ((0.1, 0.0, 0.125), (-1.0, 0.0, 0.0)),
])
def test_wall_normals_face_the_viewpoint(viewpoint, expected_normal):
    """A vertical wall seen from +x has normals along +x, seen from -x along -x."""
    settings = dataclasses.replace(PROCESSING_SETTINGS, viewpoint_m=viewpoint)
    surface_points, surface_normals = process_surface_cloud(make_wall_cloud(), settings)
    assert len(surface_points) > 500
    assert np.abs(surface_normals - np.array(expected_normal)).max() < 1e-6
    assert np.abs(surface_points[:, 0] - 0.5).max() < 1e-6


def test_plane_seen_from_below_has_normals_down():
    """The orientation follows the viewpoint and not 'up': from below the normals point down."""
    points, _ = sample_surface('plane', SURFACE_SETTINGS, SPACING_M)
    settings = dataclasses.replace(PROCESSING_SETTINGS, viewpoint_m=(0.5, 0.0, -0.5))
    _, surface_normals = process_surface_cloud(points + PHANTOM_BASE_M, settings)
    assert len(surface_normals) > 1000
    assert np.abs(surface_normals - np.array([0.0, 0.0, -1.0])).max() < 1e-6


def test_points_outside_the_box_change_nothing():
    """Points clearly outside the crop box (every side) do not change the result."""
    cloud, expected_points, expected_normals = process_shape('plane', 0)
    outside_points = np.array([
        [0.20, 0.0, 0.125], [0.80, 0.0, 0.125],      # below and above in x
        [0.5, -0.40, 0.125], [0.5, 0.40, 0.125],     # below and above in y
        [0.5, 0.0, -0.10], [0.5, 0.0, 0.60],         # below and above in z
        [0.5, 0.0, 0.0], [0.45, 0.05, 0.01],         # close to the surface but under the box
    ])
    surface_points, surface_normals = process_surface_cloud(
        np.vstack([outside_points, cloud]), PROCESSING_SETTINGS)
    assert np.array_equal(surface_points, expected_points)
    assert np.array_equal(surface_normals, expected_normals)


def test_non_finite_points_change_nothing():
    """Points with NaN or infinite values, anywhere in the array, do not change the result."""
    cloud, expected_points, expected_normals = process_shape('plane', 0)
    invalid_rows = np.array([
        [np.nan, 0.5, 0.1], [0.5, np.nan, np.nan], [np.inf, 0.0, 0.1],
        [0.5, -np.inf, 0.1], [0.5, 0.0, np.inf],
    ])
    for position in (0, len(cloud) // 2, len(cloud)):
        cloud_with_invalid = np.insert(cloud, position, invalid_rows, axis=0)
        assert len(cloud_with_invalid) == len(cloud) + len(invalid_rows)
        surface_points, surface_normals = process_surface_cloud(
            cloud_with_invalid, PROCESSING_SETTINGS)
        assert np.array_equal(surface_points, expected_points)
        assert np.array_equal(surface_normals, expected_normals)


@pytest.mark.parametrize('shape', SHAPES)
def test_stray_points_above_the_surface_are_removed(shape):
    """50 stray points 30 to 100 mm above the surface leave no point more than 3 mm off."""
    cloud = make_noisy_cloud(shape, 0)
    random_generator = np.random.default_rng(7)
    stray_points = cloud[random_generator.choice(len(cloud), size=50, replace=False)].copy()
    stray_points[:, 2] += random_generator.uniform(0.03, 0.10, size=50)
    surface_points, _ = process_surface_cloud(
        np.vstack([cloud, stray_points]), PROCESSING_SETTINGS)
    assert len(surface_points) > 1000
    assert distance_to_surface(shape, surface_points).max() < 0.003


def test_thinning_gives_fewer_points_and_more_for_a_smaller_voxel():
    """The result has fewer points than the input; a larger voxel size gives fewer points."""
    cloud = make_noisy_cloud('plane', 0)
    counts = []
    for voxel_size_m in (0.004, 0.008):
        settings = dataclasses.replace(PROCESSING_SETTINGS, voxel_size_m=voxel_size_m)
        surface_points, _ = process_surface_cloud(cloud, settings)
        counts.append(len(surface_points))
    assert counts[0] < len(cloud)
    assert counts[1] < counts[0]


def test_moving_points_onto_the_plane_and_a_point_far_away():
    """Step 6 alone: points 2 mm off a plane return to it; a point far from the cloud stays."""
    plane_points, plane_normals = sample_surface('plane', SURFACE_SETTINGS, SPACING_M)
    cloud_points = plane_points + PHANTOM_BASE_M
    chosen = np.arange(0, len(cloud_points), 7)
    points = cloud_points[chosen] + 0.002 * plane_normals[chosen]
    far_point = np.array([[0.5, 0.0, 1.0]])
    all_points = np.vstack([points, far_point])
    all_normals = np.vstack([plane_normals[chosen], [[0.0, 0.0, 1.0]]])
    original_points = all_points.copy()

    moved_points, neighbour_counts = move_points_onto_local_planes(
        all_points, all_normals, cloud_points, 0.012)

    assert moved_points.shape == all_points.shape
    assert np.abs(moved_points[:-1, 2] - PLANE_HEIGHT_M).max() < 1e-9
    # Only the height changes: moving along the normal (0, 0, 1) keeps x and y.
    assert np.abs(moved_points[:-1, :2] - all_points[:-1, :2]).max() < 1e-12
    assert np.all(neighbour_counts[:-1] >= 10)
    assert np.array_equal(moved_points[-1], far_point[0])
    assert neighbour_counts[-1] == 0
    assert np.array_equal(all_points, original_points)


def test_moving_points_refuses_normals_of_another_shape():
    """The normals must belong to the points: another shape raises a ValueError."""
    with pytest.raises(ValueError, match='normals'):
        move_points_onto_local_planes(np.zeros((4, 3)), np.zeros((3, 3)), np.zeros((5, 3)), 0.01)


def test_input_is_not_modified_and_runs_are_equal(capfd):
    """The input array stays as it is, two runs give equal results, and nothing is printed."""
    cloud = make_noisy_cloud('cylinder', 3)
    original = cloud.copy()
    first_points, first_normals = process_surface_cloud(cloud, PROCESSING_SETTINGS)
    second_points, second_normals = process_surface_cloud(cloud, PROCESSING_SETTINGS)
    assert np.array_equal(cloud, original)
    assert np.array_equal(first_points, second_points)
    assert np.array_equal(first_normals, second_normals)
    assert first_points is not cloud
    captured = capfd.readouterr()
    assert captured.out == ''
    assert captured.err == ''


@pytest.mark.parametrize('cloud, message', [
    (np.zeros((5, 2)), r'cloud_points must have shape \(N, 3\)'),
    (np.zeros(3), r'cloud_points must have shape \(N, 3\)'),
    (np.zeros((0, 3)), 'cloud_points is empty'),
])
def test_bad_cloud_shape_raises_value_error(cloud, message):
    """A cloud that is not (N, 3), or has no points, raises a ValueError naming the input."""
    with pytest.raises(ValueError, match=message):
        process_surface_cloud(cloud, PROCESSING_SETTINGS)


@pytest.mark.parametrize('changes, message', [
    ({'crop_min_m': (0.35, -0.2)}, 'crop_min_m must have 3 entries'),
    ({'crop_max_m': (0.65, 0.2, 0.25, 1.0)}, 'crop_max_m must have 3 entries'),
    ({'viewpoint_m': (0.5, 0.0)}, 'viewpoint_m must have 3 entries'),
    ({'viewpoint_m': (0.5, float('nan'), 0.6)}, 'viewpoint_m must be finite'),
    ({'crop_max_m': (0.65, float('inf'), 0.25)}, 'crop_max_m must be finite'),
    ({'crop_min_m': (0.35, -0.2, 0.25)}, 'crop_min_m must be below crop_max_m'),
    ({'crop_min_m': (0.70, -0.2, 0.02)}, 'crop_min_m must be below crop_max_m'),
    ({'neighbour_radius_m': 0.0}, 'neighbour_radius_m must be'),
    ({'neighbour_radius_m': -0.01}, 'neighbour_radius_m must be'),
    ({'voxel_size_m': 0.0}, 'voxel_size_m must be'),
    ({'voxel_size_m': -0.004}, 'voxel_size_m must be'),
    ({'minimum_neighbours': 2}, 'minimum_neighbours must be at least 3'),
])
def test_bad_settings_raise_value_error(changes, message):
    """Every unusable setting raises a ValueError whose message names the setting."""
    settings = dataclasses.replace(PROCESSING_SETTINGS, **changes)
    with pytest.raises(ValueError, match=message):
        process_surface_cloud(np.zeros((5, 3)), settings)


def test_no_points_left_after_removing_invalid_points():
    """A cloud of only NaN points raises a ValueError naming the step and the count before."""
    cloud = np.full((4, 3), np.nan)
    with pytest.raises(ValueError, match=r'after removing invalid points.*there were 4 points'):
        process_surface_cloud(cloud, PROCESSING_SETTINGS)


def test_no_points_left_after_the_crop():
    """A cloud entirely outside the box raises a ValueError naming the crop and the count."""
    cloud = np.array([[2.0, 0.0, 0.1], [0.5, 0.0, 1.0], [0.5, 0.0, 0.1], [np.nan, 0.0, 0.1]])
    cloud[2, 0] = -3.0
    with pytest.raises(ValueError, match=r'after the crop.*there were 3 points before'):
        process_surface_cloud(cloud, PROCESSING_SETTINGS)


def test_no_points_left_after_too_few_neighbours():
    """Isolated points inside the box are all dropped; the message names that step."""
    x_values, y_values = np.meshgrid(np.arange(5) * 0.05 + 0.4, np.arange(5) * 0.05 - 0.1)
    cloud = np.column_stack([x_values.ravel(), y_values.ravel(), np.full(25, 0.1)])
    with pytest.raises(ValueError, match=r'too few neighbours.*there were 25 points before'):
        process_surface_cloud(cloud, PROCESSING_SETTINGS)
