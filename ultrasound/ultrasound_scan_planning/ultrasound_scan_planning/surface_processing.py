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
Surface processing: raw point cloud in, clean surface points with outward normals out (P3-T2).

No ROS in this file. numpy arrays go in and out; Open3D is used inside the functions only, so
the rest of the project does not depend on it. All lengths are metres, all coordinates are in
the robot base frame panda_link0.

What a normal is: the unit vector that stands perpendicular on the surface. Here it points out of
the object. The ultrasound probe looks and presses the opposite way, along the inward normal.

How the normal is found: around each point, take all cloud points within neighbour_radius_m and
fit a plane to them (principal component analysis, PCA). The plane normal is the direction in
which the neighbours vary least, the eigenvector of the smallest eigenvalue of their covariance
matrix. More neighbours average out more noise; a larger radius also blurs real curvature.

Known limits:
- Within about one radius of an edge the neighbours lie on one side only, so the normals there are
  worse (up to 17 degrees on the cylinder). Scan paths should stay away from edges.
- Smoothing pulls curved surfaces slightly inwards (about 0.4 mm on the 4 cm cylinder).
- A thin layer that crosses a cube border of the thinning gives two points close together, so the
  spacing of the result is not even. The scan path generation (P3-T3) resamples the path anyway.
- Time grows with the number of neighbours: 0.2 s for clouds of up to 12,445 points, 5 s for
  200,000 points at 0.5 mm spacing. A dense camera cloud should be thinned before this module
  (Phase 6).
"""

from dataclasses import dataclass
import math

import numpy as np
import open3d as o3d


@dataclass(frozen=True)
class SurfaceProcessingSettings:
    """
    Settings of process_surface_cloud. Frozen: a settings object never changes after creation.

    crop_min_m, crop_max_m: lower and upper corner (x, y, z) of the box that is kept (panda_link0).
    viewpoint_m: camera position (x, y, z) in panda_link0; normals point to this side. This is a
        synthetic stand-in, the real position comes from tf in Phase 6.
    neighbour_radius_m: neighbours within this distance are used for the plane fit.
    minimum_neighbours: a thinned point with fewer cloud points than this within the radius is
        dropped (a stray point).
    voxel_size_m: edge of the cubes used for thinning out the points.
    """

    crop_min_m: tuple = (0.35, -0.20, 0.02)
    crop_max_m: tuple = (0.65, 0.20, 0.25)
    viewpoint_m: tuple = (0.5, 0.0, 0.6)
    neighbour_radius_m: float = 0.012
    minimum_neighbours: int = 10
    voxel_size_m: float = 0.004


def check_three_finite_values(name, value):
    """Raise ValueError, naming the setting, unless value has exactly three finite numbers."""
    try:
        values = [float(entry) for entry in value]
    except (TypeError, ValueError):
        raise ValueError(f'{name} must be three numbers (x, y, z), got {value}') from None
    if len(values) != 3:
        raise ValueError(f'{name} must have 3 entries (x, y, z), got {tuple(value)}')
    if not all(math.isfinite(entry) for entry in values):
        raise ValueError(f'{name} must be finite in every entry, got {tuple(value)}')


def validate_settings(settings):
    """Raise ValueError, naming the offending value, if the settings are unusable."""
    for name, value in (('crop_min_m', settings.crop_min_m),
                        ('crop_max_m', settings.crop_max_m),
                        ('viewpoint_m', settings.viewpoint_m)):
        check_three_finite_values(name, value)
    for axis_name, lower, upper in zip('xyz', settings.crop_min_m, settings.crop_max_m):
        if not lower < upper:
            raise ValueError(
                f'crop_min_m must be below crop_max_m in every entry, '
                f'got {lower} and {upper} for {axis_name}')
    for name, value in (('neighbour_radius_m', settings.neighbour_radius_m),
                        ('voxel_size_m', settings.voxel_size_m)):
        if not (math.isfinite(value) and value > 0.0):
            raise ValueError(f'{name} must be a finite number greater than 0, got {value}')
    if not settings.minimum_neighbours >= 3:
        raise ValueError(
            f'minimum_neighbours must be at least 3 (a plane needs three points), '
            f'got {settings.minimum_neighbours}')


def as_points_array(name, points):
    """Return points as an (N, 3) float64 array, or raise ValueError naming the argument."""
    points_array = np.asarray(points, dtype=np.float64)
    if points_array.ndim != 2 or points_array.shape[1] != 3:
        raise ValueError(f'{name} must have shape (N, 3), got {points_array.shape}')
    if len(points_array) == 0:
        raise ValueError(f'{name} is empty, there are no points to process')
    return points_array


def make_point_cloud(points):
    """Return an Open3D point cloud holding a copy of the (N, 3) array points."""
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(np.ascontiguousarray(points, dtype=np.float64))
    return cloud


def move_points_onto_local_planes(points, normals, cloud_points, neighbour_radius_m):
    """
    Return (moved_points, neighbour_counts): points moved onto the local plane of their neighbours.

    For every point p with unit normal n, the neighbours are the cloud_points within
    neighbour_radius_m of p. p is moved along n onto the plane through the mean m of its
    neighbours:  p_new = p - ((p - m) . n) * n.
    neighbour_counts[i] is the number of neighbours of point i. A point without any neighbour
    stays where it is, with count 0. Returns new arrays; the inputs are not modified.
    points, normals and cloud_points are (N, 3) arrays in metres / unit vectors, same frame.
    """
    points = as_points_array('points', points)
    normals = as_points_array('normals', normals)
    cloud_points = as_points_array('cloud_points', cloud_points)
    if normals.shape != points.shape:
        raise ValueError(
            f'normals must have the same shape as points {points.shape}, got {normals.shape}')

    cloud = make_point_cloud(cloud_points)
    search_tree = o3d.geometry.KDTreeFlann(cloud)
    moved_points = points.copy()
    neighbour_counts = np.zeros(len(points), dtype=np.int64)
    for row, (point, normal) in enumerate(zip(points, normals)):
        count, neighbour_indices, _ = search_tree.search_radius_vector_3d(
            point, neighbour_radius_m)
        neighbour_counts[row] = count
        if count == 0:
            continue
        neighbour_mean = cloud_points[np.asarray(neighbour_indices)].mean(axis=0)
        # p_new = p - ((p - m) . n) * n
        moved_points[row] = point - np.dot(point - neighbour_mean, normal) * normal
    return moved_points, neighbour_counts


def process_surface_cloud(cloud_points, settings):
    """
    Return (surface_points, surface_normals): clean surface points with outward unit normals.

    cloud_points is an (N, 3) array of metres in panda_link0. The result is two (M, 3) float64
    arrays; every normal has length 1 and points away from the object, to the side of
    settings.viewpoint_m. The input is not modified and the same input gives the same output.
    Raises ValueError for unusable settings or input, and when no points are left (the message
    says after which step, and how many points there were before).
    """
    validate_settings(settings)
    raw_points = as_points_array('cloud_points', cloud_points)

    # Step 2: points with NaN or infinite values (a camera marks invalid pixels so).
    cloud = make_point_cloud(raw_points)
    count_before = len(cloud.points)
    cloud = cloud.remove_non_finite_points(remove_nan=True, remove_infinite=True)
    if len(cloud.points) == 0:
        raise ValueError(
            f'No points left after removing invalid points (NaN or infinite); '
            f'there were {count_before} points before')

    # Step 3: keep only the box around the object (table, robot and background fall away).
    count_before = len(cloud.points)
    box = o3d.geometry.AxisAlignedBoundingBox(
        np.array(settings.crop_min_m, dtype=np.float64),
        np.array(settings.crop_max_m, dtype=np.float64))
    cloud = cloud.crop(box)
    if len(cloud.points) == 0:
        raise ValueError(
            f'No points left after the crop to the box {tuple(settings.crop_min_m)} to '
            f'{tuple(settings.crop_max_m)}; there were {count_before} points before')

    # Step 4: normals on the full cloud. The plane fit cannot tell the two sides of a plane
    # apart, so each normal may point into or out of the object. A camera only sees surfaces that
    # face it, so the normal that points to the camera is the outward one. This only holds when
    # all points were seen from that one viewpoint.
    cloud.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamRadius(settings.neighbour_radius_m),
        fast_normal_computation=False)
    cloud.orient_normals_towards_camera_location(
        np.array(settings.viewpoint_m, dtype=np.float64))
    full_cloud_points = np.asarray(cloud.points).copy()

    # Step 5: thin out. The normals were computed before this step: with all points of the cloud
    # in each fit, more points per fit average out more noise. The normals are oriented before
    # thinning because voxel_down_sample averages them (opposite normals would cancel), and the
    # average is shorter than 1, so they are scaled back to length 1 afterwards.
    thinned_cloud = cloud.voxel_down_sample(settings.voxel_size_m)
    thinned_cloud.normalize_normals()
    thinned_points = np.asarray(thinned_cloud.points).copy()
    thinned_normals = np.asarray(thinned_cloud.normals).copy()

    # Step 6: smooth and drop strays. Each thinned point is moved onto the plane of its
    # neighbours in the cloud of step 4, and dropped if it has too few neighbours: a point with
    # almost no neighbours is a stray, and its normal would be the silent default of Open3D.
    count_before = len(thinned_points)
    moved_points, neighbour_counts = move_points_onto_local_planes(
        thinned_points, thinned_normals, full_cloud_points, settings.neighbour_radius_m)
    keep = neighbour_counts >= settings.minimum_neighbours
    if not np.any(keep):
        raise ValueError(
            f'No points left after dropping points with too few neighbours (fewer than '
            f'{settings.minimum_neighbours} within {settings.neighbour_radius_m} m); '
            f'there were {count_before} points before')
    return moved_points[keep], thinned_normals[keep]
