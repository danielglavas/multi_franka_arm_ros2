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
Tests of path_generation.py (P3-T3): poses along a surface, contact rule, edges and bad input.

The library is tested against the four synthetic shapes of synthetic_surfaces.py, whose height
z(x, y) and normal are known exactly. As in test_surface_processing.py, the shapes sit at
(0.5, 0, 0) in the base frame and carry 1 mm noise, and the clouds go through
process_surface_cloud first. Waypoints are put on the true surface (z from the formula).
All lengths are metres.
"""

import dataclasses
import functools
import math

import numpy as np
import pytest
from scipy.spatial import cKDTree
from ultrasound_scan_planning.path_generation import (
    find_edge_points, generate_scan_poses, PathGenerationSettings, STATUS_OK, STATUS_REFUSED,
    STATUS_WARNING)
from ultrasound_scan_planning.surface_processing import (
    process_surface_cloud, SurfaceProcessingSettings)
from ultrasound_scan_planning.synthetic_surfaces import (
    add_gaussian_noise, height_field_derivatives, sample_surface, SHAPES, SurfaceSettings)

SURFACE_SETTINGS = SurfaceSettings()
PROCESSING_SETTINGS = SurfaceProcessingSettings()
PATH_SETTINGS = PathGenerationSettings()
PHANTOM_BASE_M = np.array([0.5, 0.0, 0.0])
SPACING_M = 0.002
NOISE_STD_M = 0.001
SEEDS = (0, 1, 2)
PLANE_HEIGHT_M = SURFACE_SETTINGS.phantom_size_m[2]
# The plane spans x from 0.405 to 0.595 and y from -0.13 to 0.13 (phantom size 0.19 x 0.26).
PLANE_X_RANGE_M = (0.405, 0.595)
PLANE_Y_RANGE_M = (-0.13, 0.13)
RANDOM_PATHS_PER_SEED = 12
MINIMUM_RANDOM_PATH_LENGTH_M = 0.04


def make_noisy_cloud(shape, seed):
    """Return the synthetic cloud of a shape in the base frame, with 1 mm noise."""
    points, _ = sample_surface(shape, SURFACE_SETTINGS, SPACING_M)
    return add_gaussian_noise(points, NOISE_STD_M, seed) + PHANTOM_BASE_M


@functools.lru_cache(maxsize=None)
def process_shape(shape, seed):
    """Return (surface_points, surface_normals) of a noisy shape; cached, do not modify."""
    surface_points, surface_normals = process_surface_cloud(
        make_noisy_cloud(shape, seed), PROCESSING_SETTINGS)
    return surface_points, surface_normals


@functools.lru_cache(maxsize=None)
def process_noise_free_plane():
    """Return (surface_points, surface_normals) of the noise-free plane; cached, do not modify."""
    points, _ = sample_surface('plane', SURFACE_SETTINGS, SPACING_M)
    return process_surface_cloud(points + PHANTOM_BASE_M, PROCESSING_SETTINGS)


def true_height_and_normals(shape, points):
    """Return the true surface height and unit normals at the x and y of the points."""
    height, slope_x, slope_y = height_field_derivatives(
        shape, SURFACE_SETTINGS, points[:, 0] - PHANTOM_BASE_M[0], points[:, 1])
    normals = np.column_stack([-slope_x, -slope_y, np.ones(len(points))])
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    return height, normals


def distance_to_surface(shape, points):
    """Return the distance of each point to the true surface: |z - z_true| * cos(slope)."""
    height, normals = true_height_and_normals(shape, points)
    return np.abs(points[:, 2] - height) * normals[:, 2]


def point_on_true_surface(shape, x, y):
    """Return the point (x, y, z_true) on the true surface of a shape placed at (0.5, 0, 0)."""
    height, _ = true_height_and_normals(shape, np.array([[x, y, 0.0]]))
    return np.array([x, y, height[0]])


def waypoints_on_true_surface(shape, xy_pairs):
    """Return an (M, 3) array of waypoints on the true surface at the given (x, y) pairs."""
    return np.array([point_on_true_surface(shape, x, y) for x, y in xy_pairs])


def angle_between_deg(vector_a, vector_b):
    """Return the angle in degrees between two vectors."""
    cosine = np.dot(vector_a, vector_b) / (np.linalg.norm(vector_a) * np.linalg.norm(vector_b))
    return math.degrees(math.acos(np.clip(cosine, -1.0, 1.0)))


def assert_rotations_are_proper(rotations):
    """Assert that every rotation is orthonormal and has determinant +1, both within 1e-9."""
    identity = np.eye(3)
    for rotation in rotations:
        assert np.abs(rotation.T @ rotation - identity).max() < 1e-9
        assert abs(np.linalg.det(rotation) - 1.0) < 1e-9


def scan_slice(path):
    """Return the slice of the scan poses (everything between approach and retreat pose)."""
    return slice(1, len(path.statuses) - 1)


def generate_on_shape(shape, seed, xy_pairs, settings=PATH_SETTINGS):
    """Return the ScanPath on a noisy shape through waypoints at the given x, y pairs."""
    surface_points, surface_normals = process_shape(shape, seed)
    return generate_scan_poses(
        surface_points, surface_normals, waypoints_on_true_surface(shape, xy_pairs), settings)


def x_axes_of_scan_poses(path):
    """Return the (n, 3) x axes of the scan poses."""
    return path.rotations[scan_slice(path), :, 0]


def test_noise_free_plane_gives_exact_poses():
    """Noise-free plane: all poses ok, on the plane, z down, y along the travel, away from base."""
    surface_points, surface_normals = process_noise_free_plane()
    waypoints = np.array([[0.45, -0.06, PLANE_HEIGHT_M], [0.55, 0.06, PLANE_HEIGHT_M]])
    path = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)

    scan = scan_slice(path)
    scan_count = len(path.statuses) - 2
    assert path.positions_m.shape == (scan_count + 2, 3)
    assert path.rotations.shape == (scan_count + 2, 3, 3)
    assert len(path.reasons) == len(path.statuses) == scan_count + 2
    assert set(path.statuses[scan]) == {STATUS_OK}
    assert all(reason == '' for reason in path.reasons)
    assert_rotations_are_proper(path.rotations)

    assert np.abs(path.positions_m[scan, 2] - PLANE_HEIGHT_M).max() < 1e-6
    assert np.abs(path.rotations[scan, :, 2] - np.array([0.0, 0.0, -1.0])).max() < 1e-6
    expected_travel = np.array([0.10, 0.12, 0.0]) / np.hypot(0.10, 0.12)
    assert np.abs(path.rotations[scan, :, 1] - expected_travel).max() < 1e-6

    steps = np.linalg.norm(np.diff(path.positions_m[scan], axis=0), axis=1)
    assert steps.max() <= PATH_SETTINGS.point_spacing_m + 1e-9
    assert steps.max() - steps.min() < 1e-6
    assert np.abs(path.waypoints_on_surface_m - waypoints).max() < 1e-6
    assert np.abs(path.positions_m[1] - path.waypoints_on_surface_m[0]).max() < 1e-6
    assert np.abs(path.positions_m[-2] - path.waypoints_on_surface_m[1]).max() < 1e-6


def test_offset_and_approach_poses():
    """An offset lifts the scan poses; approach and retreat lie above the ends, same rotation."""
    surface_points, surface_normals = process_noise_free_plane()
    waypoints = np.array([[0.45, -0.06, PLANE_HEIGHT_M], [0.55, 0.06, PLANE_HEIGHT_M]])
    settings = dataclasses.replace(PATH_SETTINGS, surface_offset_m=0.010)
    path = generate_scan_poses(surface_points, surface_normals, waypoints, settings)

    scan = scan_slice(path)
    assert_rotations_are_proper(path.rotations)
    assert np.abs(path.positions_m[scan, 2] - (PLANE_HEIGHT_M + 0.010)).max() < 1e-6
    for approach_index, scan_index in ((0, 1), (-1, -2)):
        approach = path.positions_m[approach_index]
        scan_position = path.positions_m[scan_index]
        assert abs(approach[2] - (PLANE_HEIGHT_M + 0.010 + 0.05)) < 1e-6
        assert np.abs(approach[:2] - scan_position[:2]).max() < 1e-6
        assert np.array_equal(path.rotations[approach_index], path.rotations[scan_index])
        assert path.statuses[approach_index] == STATUS_OK
        assert path.reasons[approach_index] == ''
    assert path.segment_indices[0] == 0
    assert path.segment_indices[-1] == 0


def make_random_paths(shape, seed):
    """Return a list of (2, 3) waypoint arrays: random straight paths at least 4 cm long."""
    surface_points, _ = process_shape(shape, seed)
    random_generator = np.random.default_rng(1)
    paths = []
    while len(paths) < RANDOM_PATHS_PER_SEED:
        first, second = random_generator.integers(0, len(surface_points), size=2)
        if (np.linalg.norm(surface_points[first] - surface_points[second])
                < MINIMUM_RANDOM_PATH_LENGTH_M):
            continue
        paths.append(waypoints_on_true_surface(
            shape, [(surface_points[first, 0], surface_points[first, 1]),
                    (surface_points[second, 0], surface_points[second, 1])]))
    return paths


@pytest.mark.parametrize('shape', SHAPES)
def test_random_paths_on_all_shapes(shape):
    """Random paths on noisy shapes: poses near the true surface and normal, few refused."""
    refused_count = 0
    pose_count = 0
    for seed in SEEDS:
        surface_points, surface_normals = process_shape(shape, seed)
        for waypoints in make_random_paths(shape, seed):
            path = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
            assert_rotations_are_proper(path.rotations)
            scan = scan_slice(path)
            positions = path.positions_m[scan]
            statuses = np.array(path.statuses[scan])
            distance_m = distance_to_surface(shape, positions)
            _, true_normals = true_height_and_normals(shape, positions)
            minus_z_axes = -path.rotations[scan, :, 2]
            angle_deg = np.degrees(np.arccos(np.clip(
                np.sum(minus_z_axes * true_normals, axis=1), -1.0, 1.0)))
            ok = statuses == STATUS_OK
            warning = statuses == STATUS_WARNING
            assert distance_m[ok].max(initial=0.0) < 0.0010
            assert angle_deg[ok].max(initial=0.0) < 4.0
            assert distance_m[warning].max(initial=0.0) < 0.0015
            assert angle_deg[warning].max(initial=0.0) < 9.0
            refused_count += int(np.sum(statuses == STATUS_REFUSED))
            pose_count += len(statuses)
    assert pose_count > 500
    assert refused_count < 0.10 * pose_count


def test_cylinder_along_its_axis_and_around_it():
    """Cylinder: a path along the axis and a path around the top are all ok and follow it."""
    along = generate_on_shape('cylinder', 0, [(0.5, -0.08), (0.5, 0.08)])
    assert_rotations_are_proper(along.rotations)
    assert set(along.statuses[scan_slice(along)]) == {STATUS_OK}

    cylinder_radius_m = SURFACE_SETTINGS.cylinder_radius_m
    around_waypoints = [
        (0.5 + cylinder_radius_m * math.sin(math.radians(angle_deg)), 0.0)
        for angle_deg in (-25.0, 25.0)]
    around = generate_on_shape('cylinder', 0, around_waypoints)
    assert_rotations_are_proper(around.rotations)
    scan = scan_slice(around)
    assert set(around.statuses[scan]) == {STATUS_OK}
    positions = around.positions_m[scan]
    assert distance_to_surface('cylinder', positions).max() < 0.001
    # The z axis points at the cylinder axis, the line x = 0.5, z = radius.
    for position, rotation in zip(positions, around.rotations[scan]):
        to_axis = np.array([0.5 - position[0], 0.0, cylinder_radius_m - position[2]])
        assert angle_between_deg(rotation[:, 2], to_axis) < 5.0


def test_out_and_back_keeps_the_orientation():
    """Going out and back along a line needs no turn: every x axis stays near the first one."""
    path = generate_on_shape('plane', 0, [(0.5, -0.04), (0.5, 0.04), (0.5, -0.04)])
    assert_rotations_are_proper(path.rotations)
    x_axes = path.rotations[:, :, 0]
    for x_axis in x_axes:
        assert angle_between_deg(x_axis, x_axes[0]) < 3.0


def test_corners_turn_the_probe_smoothly():
    """An L corner turns x by about 90 degrees, a 150 degree corner by about 30, in small steps."""
    l_path = generate_on_shape('plane', 0, [(0.5, -0.04), (0.5, 0.0), (0.54, 0.0)])
    assert_rotations_are_proper(l_path.rotations)
    x_axes = x_axes_of_scan_poses(l_path)
    steps = [angle_between_deg(a, b) for a, b in zip(x_axes[:-1], x_axes[1:])]
    assert max(steps) < 40.0
    assert abs(angle_between_deg(x_axes[0], x_axes[-1]) - 90.0) < 5.0

    # Second leg turned by 30 degrees from the first (interior angle 150 degrees).
    turn = math.radians(30.0)
    corner_end = (0.5 + 0.04 * math.sin(turn), 0.04 * math.cos(turn))
    bent_path = generate_on_shape('plane', 0, [(0.5, -0.04), (0.5, 0.0), corner_end])
    assert_rotations_are_proper(bent_path.rotations)
    x_axes = x_axes_of_scan_poses(bent_path)
    steps = [angle_between_deg(a, b) for a, b in zip(x_axes[:-1], x_axes[1:])]
    assert max(steps) < 20.0
    assert abs(angle_between_deg(x_axes[0], x_axes[-1]) - 30.0) < 5.0


def test_camera_side_points_away_from_the_base():
    """Going +x or -x along the same line both give a y axis pointing away from the base (+x)."""
    for xy_pairs in ([(0.45, 0.0), (0.55, 0.0)], [(0.55, 0.0), (0.45, 0.0)]):
        path = generate_on_shape('plane', 0, xy_pairs)
        assert_rotations_are_proper(path.rotations)
        y_axes = path.rotations[scan_slice(path), :, 1]
        assert y_axes[:, 0].min() > 0.99


@functools.lru_cache(maxsize=None)
def process_plane_with_hole(hole_diameter_m):
    """Return (surface_points, surface_normals) of the noisy plane with a hole at (0.5, 0)."""
    cloud = make_noisy_cloud('plane', 0)
    distance_to_centre = np.hypot(cloud[:, 0] - 0.5, cloud[:, 1])
    kept_cloud = cloud[distance_to_centre >= hole_diameter_m / 2.0]
    return process_surface_cloud(kept_cloud, PROCESSING_SETTINGS)


@pytest.mark.parametrize('hole_diameter_m, expected_status, expected_word', [
    (0.020, STATUS_WARNING, 'bridged'),
    (0.050, STATUS_REFUSED, 'gap'),
])
def test_holes_are_bridged_or_refused(hole_diameter_m, expected_status, expected_word):
    """A small hole under the face centre is bridged (warning), a big one is refused (gap)."""
    surface_points, surface_normals = process_plane_with_hole(hole_diameter_m)
    waypoints = waypoints_on_true_surface('plane', [(0.5, -0.07), (0.5, 0.07)])
    path = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
    assert_rotations_are_proper(path.rotations)
    scan = scan_slice(path)
    middle_index = 1 + int(np.argmin(np.hypot(
        path.positions_m[scan, 0] - 0.5, path.positions_m[scan, 1])))
    assert path.statuses[middle_index] == expected_status
    assert expected_word in path.reasons[middle_index]
    if hole_diameter_m < 0.03:
        assert STATUS_REFUSED not in path.statuses


@pytest.mark.parametrize('path_x_m, expected_status, expected_word', [
    (0.592, STATUS_REFUSED, 'tips over'),
    (0.585, STATUS_WARNING, 'near the edge'),
    (0.575, STATUS_OK, ''),
])
def test_paths_near_the_edge_of_the_plane(path_x_m, expected_status, expected_word):
    """Along the plane edge at x = 0.595: 3 mm inside tips over, 10 mm warns, 20 mm is fine."""
    path = generate_on_shape('plane', 0, [(path_x_m, -0.05), (path_x_m, 0.05)])
    assert_rotations_are_proper(path.rotations)
    scan = scan_slice(path)
    assert set(path.statuses[scan]) == {expected_status}
    for reason in path.reasons[scan]:
        assert expected_word in reason


def test_edge_points_lie_at_the_border_of_the_plane():
    """Edge points of the noisy plane are at its border, on all four sides, and not inside."""
    surface_points, surface_normals = process_shape('plane', 0)
    is_edge = find_edge_points(surface_points, surface_normals, 0.012, 90.0)
    assert is_edge.shape == (len(surface_points),)
    assert is_edge.dtype == bool

    x_values, y_values = surface_points[:, 0], surface_points[:, 1]
    distances_to_sides = np.column_stack([
        x_values - PLANE_X_RANGE_M[0], PLANE_X_RANGE_M[1] - x_values,
        y_values - PLANE_Y_RANGE_M[0], PLANE_Y_RANGE_M[1] - y_values])
    distance_to_border = distances_to_sides.min(axis=1)
    assert is_edge.sum() > 20
    assert distance_to_border[is_edge].max() < 0.005
    assert not np.any(is_edge[distance_to_border > 0.008])
    for side in range(4):
        assert np.any(is_edge & (distances_to_sides[:, side] < 0.005))


def find_edge_points_with_plain_loop(surface_points, surface_normals, radius_m, min_gap_deg):
    """
    Return the edge flags of find_edge_points, computed with a plain loop over the points.

    The rule: the neighbours within radius_m (not the point itself) are projected onto the plane
    perpendicular to the point's normal and sorted by angle; the point is an edge point if the
    largest gap between neighbouring angles (including the wrap-around) is wider than min_gap_deg,
    or if it has fewer than 3 neighbours. Written for clarity, not speed: it is the reference
    that the vectorised find_edge_points must match exactly.
    """
    maximum_gap_rad = math.radians(min_gap_deg)
    neighbour_lists = cKDTree(surface_points).query_ball_point(surface_points, radius_m)
    is_edge = np.zeros(len(surface_points), dtype=bool)
    for index, neighbour_list in enumerate(neighbour_lists):
        neighbour_indices = np.asarray([other for other in neighbour_list if other != index],
                                       dtype=np.intp)
        if len(neighbour_indices) < 3:
            is_edge[index] = True
            continue
        normal = surface_normals[index] / np.linalg.norm(surface_normals[index])
        # Two unit vectors that span the plane perpendicular to the normal.
        helper_axis = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 \
            else np.array([0.0, 1.0, 0.0])
        plane_axis_one = np.cross(normal, helper_axis)
        plane_axis_one /= np.linalg.norm(plane_axis_one)
        plane_axis_two = np.cross(normal, plane_axis_one)
        offsets = surface_points[neighbour_indices] - surface_points[index]
        angles = np.sort(np.arctan2(offsets @ plane_axis_two, offsets @ plane_axis_one))
        # The last gap wraps around from the largest angle to the smallest one plus 2 pi.
        gaps = np.diff(np.concatenate([angles, [angles[0] + 2.0 * math.pi]]))
        is_edge[index] = gaps.max() > maximum_gap_rad
    return is_edge


@pytest.mark.parametrize('shape', ['plane', 'cylinder', 'step'])
def test_edge_search_matches_the_plain_loop_exactly(shape):
    """The chunked, vectorised find_edge_points gives the same array as a plain loop."""
    if shape == 'step':
        # The step is here because its wall normal (-1, 0, 0) is the only test surface that
        # reaches the |n_x| >= 0.9 branch of in_plane_axes (helper axis (0, 1, 0)).
        surface_points, surface_normals = make_step_surface()
    else:
        surface_points, surface_normals = process_shape(shape, 0)
    if shape == 'plane':
        assert len(surface_points) > 2000   # more than one chunk, so the chunk border is crossed
    expected = find_edge_points_with_plain_loop(surface_points, surface_normals, 0.012, 90.0)
    assert expected.any() and not expected.all()
    assert np.array_equal(find_edge_points(surface_points, surface_normals, 0.012, 90.0), expected)


def test_input_is_not_modified_and_runs_are_equal(capfd):
    """The inputs stay as they are, two runs give equal results, and nothing is printed."""
    surface_points, surface_normals = process_shape('cylinder', 0)
    waypoints = waypoints_on_true_surface('cylinder', [(0.49, -0.06), (0.51, 0.06)])
    original_points = surface_points.copy()
    original_normals = surface_normals.copy()
    original_waypoints = waypoints.copy()
    first = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
    second = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
    assert np.array_equal(surface_points, original_points)
    assert np.array_equal(surface_normals, original_normals)
    assert np.array_equal(waypoints, original_waypoints)
    assert np.array_equal(first.positions_m, second.positions_m)
    assert np.array_equal(first.rotations, second.rotations)
    assert first.statuses == second.statuses
    assert first.reasons == second.reasons
    assert np.array_equal(first.segment_indices, second.segment_indices)
    assert np.array_equal(first.waypoints_on_surface_m, second.waypoints_on_surface_m)
    captured = capfd.readouterr()
    assert captured.out == ''
    assert captured.err == ''


def test_segment_indices_follow_the_waypoints():
    """With three waypoints, the poses of the first leg have index 0 and of the second index 1."""
    surface_points, surface_normals = process_noise_free_plane()
    waypoints = np.array([[0.45, -0.05, PLANE_HEIGHT_M], [0.50, 0.0, PLANE_HEIGHT_M],
                          [0.55, -0.05, PLANE_HEIGHT_M]])
    path = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
    assert path.segment_indices[0] == 0
    assert path.segment_indices[-1] == 1
    assert path.waypoints_on_surface_m.shape == (3, 3)
    assert np.all(np.diff(path.segment_indices) >= 0)
    assert set(path.segment_indices.tolist()) == {0, 1}


def valid_flat_surface():
    """Return a tiny valid (points, normals, waypoints) triple for the error tests."""
    surface_points, surface_normals = process_noise_free_plane()
    waypoints = np.array([[0.45, 0.0, PLANE_HEIGHT_M], [0.55, 0.0, PLANE_HEIGHT_M]])
    return surface_points, surface_normals, waypoints


def test_single_waypoint_raises_value_error():
    """One waypoint is not a path: the message says at least 2 are needed."""
    surface_points, surface_normals, _ = valid_flat_surface()
    with pytest.raises(ValueError, match='at least 2'):
        generate_scan_poses(surface_points, surface_normals, np.array([[0.5, 0.0, 0.125]]),
                            PATH_SETTINGS)


def test_waypoints_of_wrong_shape_raise_value_error():
    """Waypoints of shape (2, 2) raise a ValueError naming the shape."""
    surface_points, surface_normals, _ = valid_flat_surface()
    with pytest.raises(ValueError, match=r'waypoints must have shape \(M, 3\)'):
        generate_scan_poses(surface_points, surface_normals, np.zeros((2, 2)), PATH_SETTINGS)


def test_nan_waypoint_raises_value_error():
    """A NaN in a waypoint raises a ValueError naming the waypoints."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    waypoints[1, 1] = np.nan
    with pytest.raises(ValueError, match='waypoints must be finite'):
        generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)


def test_empty_surface_raises_value_error():
    """A surface without points raises a ValueError naming surface_points."""
    _, _, waypoints = valid_flat_surface()
    with pytest.raises(ValueError, match='surface_points is empty'):
        generate_scan_poses(np.zeros((0, 3)), np.zeros((0, 3)), waypoints, PATH_SETTINGS)


def test_normals_of_another_shape_raise_value_error():
    """Normals that do not match the points raise a ValueError naming surface_normals."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    with pytest.raises(ValueError, match='surface_normals must have the same shape'):
        generate_scan_poses(surface_points, surface_normals[:-1], waypoints, PATH_SETTINGS)


def test_non_finite_surface_raises_value_error():
    """A NaN in the surface points raises a ValueError."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    surface_points = surface_points.copy()
    surface_points[3, 0] = np.nan
    with pytest.raises(ValueError, match='must be finite'):
        generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)


def test_waypoint_far_above_the_surface_raises_value_error():
    """A waypoint 0.1 m above the plane raises a ValueError naming its index and the distance."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    waypoints[1, 2] += 0.1
    with pytest.raises(ValueError, match=r'waypoint 1 is 100\.\d mm from the surface'):
        generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)


def test_double_click_raises_value_error():
    """Two waypoints 1 mm apart raise a ValueError naming both indices."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    waypoints[1] = waypoints[0] + np.array([0.001, 0.0, 0.0])
    with pytest.raises(ValueError, match=r'waypoints 0 and 1 are only 1\.\d mm apart'):
        generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)


def test_opposite_normals_at_the_waypoints_raise_value_error():
    """Normals at the two ends that cancel leave no viewing direction: a ValueError."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    flipped_normals = surface_normals.copy()
    flipped_normals[surface_points[:, 0] > 0.5] *= -1.0
    with pytest.raises(ValueError, match='opposite directions'):
        generate_scan_poses(surface_points, flipped_normals, waypoints, PATH_SETTINGS)


def make_step_surface():
    """
    Return (points, normals) of a step built directly on a 2 mm grid, y from -0.06 to 0.06 m.

    Lower level z = 0.10 for x from 0.44 to 0.498, upper level z = 0.14 for x from 0.502 to 0.56
    (both with normal (0, 0, 1)), and a vertical wall at x = 0.5 from z = 0.102 to 0.138 whose
    normal (-1, 0, 0) faces the lower level.
    """
    y_values = np.arange(-30, 31) * 0.002
    point_blocks = []
    normal_blocks = []
    for x_values, height_m in ((np.arange(220, 250) * 0.002, 0.10),
                               (np.arange(251, 281) * 0.002, 0.14)):
        grid_x, grid_y = np.meshgrid(x_values, y_values)
        point_blocks.append(np.column_stack(
            [grid_x.ravel(), grid_y.ravel(), np.full(grid_x.size, height_m)]))
        normal_blocks.append(np.tile([0.0, 0.0, 1.0], (grid_x.size, 1)))
    wall_z, wall_y = np.meshgrid(np.arange(51, 70) * 0.002, y_values)
    point_blocks.append(np.column_stack(
        [np.full(wall_z.size, 0.5), wall_y.ravel(), wall_z.ravel()]))
    normal_blocks.append(np.tile([-1.0, 0.0, 0.0], (wall_z.size, 1)))
    return np.vstack(point_blocks), np.vstack(normal_blocks)


def test_surface_that_turns_away_names_the_legs_and_the_fix():
    """
    A wall between two flat clicks is seen edge-on, so the leg fails with a ValueError.

    The message names waypoints 0 and 1 and says to add a waypoint. With a third waypoint on
    the wall each leg gets its own viewing direction: a path comes back with some ok poses.
    """
    surface_points, surface_normals = make_step_surface()
    two_waypoints = np.array([[0.47, 0.0, 0.10], [0.53, 0.0, 0.14]])
    with pytest.raises(ValueError) as error_info:
        generate_scan_poses(surface_points, surface_normals, two_waypoints, PATH_SETTINGS)
    message = str(error_info.value).lower()
    assert 'waypoints 0 and 1' in message
    assert 'add a waypoint' in message

    three_waypoints = np.array([[0.47, 0.0, 0.10], [0.5, 0.0, 0.12], [0.53, 0.0, 0.14]])
    path = generate_scan_poses(surface_points, surface_normals, three_waypoints, PATH_SETTINGS)
    assert STATUS_OK in path.statuses


def distance_to_true_step_in_xz(positions):
    """
    Return the distance of each position to the true step in the x-z plane (metres).

    The step is the floor z = 0.10 for x <= 0.5, the wall x = 0.5 for z from 0.10 to 0.14 and the
    top z = 0.14 for x >= 0.5. The floor and the top are treated as rays that end at the wall.
    """
    x_values, z_values = positions[:, 0], positions[:, 2]
    distance_to_floor = np.hypot(np.maximum(x_values - 0.5, 0.0), z_values - 0.10)
    distance_to_wall = np.hypot(x_values - 0.5, np.clip(z_values, 0.10, 0.14) - z_values)
    distance_to_top = np.hypot(np.minimum(x_values - 0.5, 0.0), z_values - 0.14)
    return np.minimum(np.minimum(distance_to_floor, distance_to_wall), distance_to_top)


def test_refused_poses_stay_on_the_path():
    """
    On the step, refused poses keep their point on the path and do not jump into the air.

    Before the change a refused pose was moved to T + w0 z of the contact refit, which put it up
    to 44 mm off the path at the inner corner. Now every scan pose lies within 2 mm of the true
    step, between x = 0.47 and 0.53, and 7 of them are refused.
    """
    surface_points, surface_normals = make_step_surface()
    waypoints = np.array([[0.47, 0.0, 0.10], [0.5, 0.0, 0.12], [0.53, 0.0, 0.14]])
    path = generate_scan_poses(surface_points, surface_normals, waypoints, PATH_SETTINGS)
    assert_rotations_are_proper(path.rotations)
    scan = scan_slice(path)
    scan_positions = path.positions_m[scan]
    assert np.all(distance_to_true_step_in_xz(scan_positions) < 0.002)
    assert np.all((scan_positions[:, 0] > 0.47 - 1e-9) & (scan_positions[:, 0] < 0.53 + 1e-9))
    assert path.statuses[scan].count(STATUS_REFUSED) == 7


@pytest.mark.parametrize('changes, message', [
    ({'point_spacing_m': 0.0}, 'point_spacing_m must be'),
    ({'point_spacing_m': -0.005}, 'point_spacing_m must be'),
    ({'approach_distance_m': 0.0}, 'approach_distance_m must be'),
    ({'fit_radius_m': float('nan')}, 'fit_radius_m must be'),
    ({'direction_window_m': -1.0}, 'direction_window_m must be'),
    ({'contact_tolerance_m': 0.0}, 'contact_tolerance_m must be'),
    ({'centre_contact_radius_m': 0.0}, 'centre_contact_radius_m must be'),
    ({'min_support_area_m2': 0.0}, 'min_support_area_m2 must be'),
    ({'gap_band_m': -0.001}, 'gap_band_m must be'),
    ({'edge_radius_m': float('inf')}, 'edge_radius_m must be'),
    ({'reliable_edge_distance_m': 0.0}, 'reliable_edge_distance_m must be'),
    ({'surface_offset_m': float('nan')}, 'surface_offset_m must be'),
    ({'surface_offset_m': float('inf')}, 'surface_offset_m must be'),
    ({'probe_face_size_m': (0.076,)}, 'probe_face_size_m must have 2 entries'),
    ({'probe_face_size_m': (0.076, 0.03, 0.01)}, 'probe_face_size_m must have 2 entries'),
    ({'probe_face_size_m': (0.076, 0.0)}, 'probe_face_size_m must be'),
    ({'max_bridge_fraction': 0.0}, 'max_bridge_fraction must be'),
    ({'max_bridge_fraction': 1.5}, 'max_bridge_fraction must be'),
    ({'edge_min_gap_deg': 0.0}, 'edge_min_gap_deg must be'),
    ({'edge_min_gap_deg': 360.0}, 'edge_min_gap_deg must be'),
    ({'min_centre_margin_m': -0.001}, 'min_centre_margin_m must be'),
])
def test_bad_settings_raise_value_error(changes, message):
    """Every unusable setting raises a ValueError whose message names the setting."""
    surface_points, surface_normals, waypoints = valid_flat_surface()
    settings = dataclasses.replace(PATH_SETTINGS, **changes)
    with pytest.raises(ValueError, match=message):
        generate_scan_poses(surface_points, surface_normals, waypoints, settings)


@pytest.mark.parametrize('radius_m, min_gap_deg, message', [
    (0.0, 90.0, 'radius_m must be'),
    (0.012, 0.0, 'min_gap_deg must be'),
    (0.012, 360.0, 'min_gap_deg must be'),
])
def test_bad_edge_search_arguments_raise_value_error(radius_m, min_gap_deg, message):
    """find_edge_points names the argument that is unusable."""
    surface_points, surface_normals, _ = valid_flat_surface()
    with pytest.raises(ValueError, match=message):
        find_edge_points(surface_points, surface_normals, radius_m, min_gap_deg)
