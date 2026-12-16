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
Path generation: clicked waypoints on the surface in, probe_tip poses along it out (P3-T3).

No ROS in this file; only numpy and scipy. All lengths are metres, all angles degrees, and all
coordinates are in the robot base frame panda_link0. The input is the output of
surface_processing.process_surface_cloud: thinned surface points about 4 mm apart, with unit
normals that point OUT of the object.

The probe frame probe_tip (ARCHITECTURE.md section 6):
- z points out of the transducer face into the object (the inward normal, so z = -n),
- x runs along the transducer array, across the line of travel,
- y completes the right-handed frame (x = y cross z) and lies along the line of travel.
The image plane is the x-z plane. It stands across the line of travel, so a sweep fills a volume.
Turning the probe by 180 degrees about z keeps the image plane, so the sign of y is free; it is
chosen so that y points away from the robot base (the camera side of the mount).

Every pose gets a status (ok, warning, refused) with a reason, so that the node of P3-T4 can colour
the path. The library never moves a waypoint and never raises for a pose that fails the contact
rule; it only marks that pose.

The contact rule: the flat probe face is put down on the surface along z. The surface points that
touch the face form the support outline (their convex hull in face coordinates). The probe tips
over when the face centre is not safely inside that outline, and it falls through when the surface
under the centre is missing (a hole).
"""

from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree, ConvexHull, QhullError

STATUS_OK = 'ok'
STATUS_WARNING = 'warning'
STATUS_REFUSED = 'refused'

# Reason texts. The tests (and the node) search them for the key word named in the comment.
# Key words: 'no surface', 'tips over', 'support area', 'bridged', 'gap', 'near the edge'.
# 'gap' must not appear in the other texts, so that a search for it finds only REASON_GAP.
REASON_NO_SURFACE = 'no surface under the probe face'
REASON_TIPS_OVER = 'the probe tips over: the support outline does not hold its centre'
REASON_SUPPORT_AREA = 'support area too small'
REASON_BRIDGED = 'bridged hole under the probe centre (soft material may give way)'
REASON_GAP = 'gap under the probe centre is too wide'
REASON_NEAR_EDGE = 'near the edge of the seen surface (tilt less certain)'

# A local surface fit needs at least this many points, else the radius grows (a plane needs 3
# points; 10 average out the noise).
MINIMUM_FIT_NEIGHBOURS = 10
# The radius of a local fit is tried at 1, 2 and 4 times fit_radius_m: bridges holes in the cloud.
FIT_RADIUS_GROWTH_FACTORS = (1.0, 2.0, 4.0)
# Iterations of "fit, move onto the fitted surface": the fit changes a little when q moves.
SURFACE_PROJECTION_ITERATIONS = 5
# Iterations of "put the face down, fit a plane to the touching points, use it as new z".
CONTACT_FIT_ITERATIONS = 3
# Step of the dense path between two waypoints (it is resampled afterwards to point_spacing_m).
DENSE_PATH_STEP_M = 0.001
# Smallest accepted cosine between viewing direction and surface normal; below it the surface
# is seen almost edge-on and the projection along the viewing direction is not trustworthy.
MINIMUM_VIEW_COSINE = 0.1
# A waypoint further than this many fit radii from the surface was clicked next to the object.
MAXIMUM_WAYPOINT_DISTANCE_IN_FIT_RADII = 4.0
# The face candidates are searched this far beyond the circle around the face (metres).
FACE_SEARCH_MARGIN_M = 0.005
# Shortest vector that still gives a direction (view direction sum, travel direction).
MINIMUM_VIEW_SUM_LENGTH = 1e-6
MINIMUM_TRAVEL_LENGTH = 1e-9
# Tolerance when counting resampling steps, so that 0.1 / 0.005 does not round up to 21 steps.
STEP_COUNT_TOLERANCE = 1e-9
# A point with fewer neighbours than this is an edge point (no angular sectors can be judged).
MINIMUM_EDGE_NEIGHBOURS = 3
# The edge search handles this many points at once. It bounds the memory: the arrays per chunk are
# (rows, longest neighbour list, 3) floats, about 15 MB for the clouds of this project.
EDGE_SEARCH_CHUNK_ROWS = 2000


@dataclass(frozen=True)
class PathGenerationSettings:
    """
    Settings of generate_scan_poses. Frozen: a settings object never changes after creation.

    point_spacing_m: largest distance between neighbouring scan poses along the path.
    surface_offset_m: positive lifts every scan pose off the surface (along -z), negative presses
        in.
    approach_distance_m: approach and retreat poses lie this far above the first and last scan
        pose (along -z).
    fit_radius_m: radius of the local surface fit at a point.
    direction_window_m: the travel direction is averaged over +- this arc length.
    probe_face_size_m: (size along probe x, size along probe y) of the flat face. Stand-in: the
        housing size from probe_geometry.yaml; the real face size is an open lab item.
    contact_tolerance_m: a surface point this close to the lowered face touches it.
    centre_contact_radius_m: a touching point this close to the face centre means the centre
        touches.
    min_centre_margin_m: the centre must lie at least this far inside the support outline.
    min_support_area_m2: smallest support outline.
    max_bridge_fraction: longest gap under the centre that may be bridged, as a fraction of the
        face size on that axis.
    gap_band_m: touching points within this distance of a face axis are used to measure the gap.
    edge_radius_m: neighbour radius of the edge-point search.
    edge_min_gap_deg: a point whose neighbours leave an empty sector wider than this is an edge
        point.
    reliable_edge_distance_m: a pose closer than this to an edge point gets a warning.
    """

    point_spacing_m: float = 0.005
    surface_offset_m: float = 0.0
    approach_distance_m: float = 0.05
    fit_radius_m: float = 0.010
    direction_window_m: float = 0.010
    probe_face_size_m: tuple = (0.076, 0.030)
    contact_tolerance_m: float = 0.002
    centre_contact_radius_m: float = 0.003
    min_centre_margin_m: float = 0.005
    min_support_area_m2: float = 1e-4
    max_bridge_fraction: float = 0.6
    gap_band_m: float = 0.002
    edge_radius_m: float = 0.012
    edge_min_gap_deg: float = 90.0
    reliable_edge_distance_m: float = 0.012


@dataclass(frozen=True)
class ScanPath:
    """
    Result of generate_scan_poses: K poses of probe_tip in panda_link0.

    Pose 0 is the approach pose, pose K-1 the retreat pose, poses 1 to K-2 are the scan poses.
    positions_m: (K, 3) float64, position of probe_tip in metres.
    rotations: (K, 3, 3) float64; the columns are the x, y and z axes of probe_tip in panda_link0
        (the rotation matrix from probe_tip to panda_link0).
    statuses: tuple of K strings, STATUS_OK, STATUS_WARNING or STATUS_REFUSED.
    reasons: tuple of K strings, empty for ok; several reasons are joined with '; '.
    segment_indices: (K,) int array; i means the pose lies between waypoints i and i+1 (the
        approach pose has 0, the retreat pose M-2).
    waypoints_on_surface_m: (M, 3) the waypoints after projection onto the surface.
    """

    positions_m: np.ndarray
    rotations: np.ndarray
    statuses: tuple
    reasons: tuple
    segment_indices: np.ndarray
    waypoints_on_surface_m: np.ndarray


@dataclass(frozen=True)
class FaceContact:
    """
    Result of putting the probe face down on the surface once (see put_face_down).

    under_count: number of surface points under the face (inside its rectangle).
    lowest_height_m: w0, the distance along z from the tip to the first point that touches the
        face (only meaningful when under_count > 0, else 0).
    touching_points_m: (n, 3) the touching points, in panda_link0.
    centre_touches: True if a touching point lies within centre_contact_radius_m of the centre.
    outline_valid: True if the touching points span a support outline (a convex hull with area).
    centre_margin_m: distance of the face centre to the support outline, positive inside.
    support_area_m2: area of the support outline.
    touching_uv_m: (n, 2) the touching points in face coordinates (u along x, v along y).
    """

    under_count: int
    lowest_height_m: float
    touching_points_m: np.ndarray
    centre_touches: bool
    outline_valid: bool
    centre_margin_m: float
    support_area_m2: float
    touching_uv_m: np.ndarray


def check_positive_number(name, value):
    """Raise ValueError, naming the setting, unless value is a finite number greater than 0."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(
            f'{name} must be a finite number greater than 0, got {value!r}') from None
    if not (math.isfinite(number) and number > 0.0):
        raise ValueError(f'{name} must be a finite number greater than 0, got {value!r}')


def validate_settings(settings):
    """Raise ValueError, naming the offending value, if the settings are unusable."""
    for name in ('point_spacing_m', 'approach_distance_m', 'fit_radius_m', 'direction_window_m',
                 'contact_tolerance_m', 'centre_contact_radius_m', 'min_support_area_m2',
                 'gap_band_m', 'edge_radius_m', 'reliable_edge_distance_m'):
        check_positive_number(name, getattr(settings, name))
    try:
        offset = float(settings.surface_offset_m)
    except (TypeError, ValueError):
        raise ValueError(
            f'surface_offset_m must be a finite number, got {settings.surface_offset_m!r}'
        ) from None
    if not math.isfinite(offset):
        raise ValueError(f'surface_offset_m must be a finite number, got {offset}')

    try:
        face_size = tuple(settings.probe_face_size_m)
    except TypeError:
        raise ValueError(
            f'probe_face_size_m must be two numbers (size along x, size along y), '
            f'got {settings.probe_face_size_m!r}') from None
    if len(face_size) != 2:
        raise ValueError(
            f'probe_face_size_m must have 2 entries (size along x, size along y), got {face_size}')
    for entry in face_size:
        check_positive_number('probe_face_size_m', entry)

    try:
        bridge_fraction = float(settings.max_bridge_fraction)
    except (TypeError, ValueError):
        bridge_fraction = math.nan
    if not 0.0 < bridge_fraction <= 1.0:
        raise ValueError(
            f'max_bridge_fraction must be in (0, 1], got {settings.max_bridge_fraction!r}')
    try:
        edge_gap = float(settings.edge_min_gap_deg)
    except (TypeError, ValueError):
        edge_gap = math.nan
    if not 0.0 < edge_gap < 360.0:
        raise ValueError(
            f'edge_min_gap_deg must be in (0, 360) degrees, got {settings.edge_min_gap_deg!r}')
    try:
        margin = float(settings.min_centre_margin_m)
    except (TypeError, ValueError):
        margin = math.nan
    if not (math.isfinite(margin) and margin >= 0.0):
        raise ValueError(
            f'min_centre_margin_m must be a finite number, not negative, '
            f'got {settings.min_centre_margin_m!r}')


def check_surface_arrays(surface_points, surface_normals):
    """Return both inputs as (N, 3) float64 arrays, or raise ValueError naming the problem."""
    points = np.asarray(surface_points, dtype=np.float64)
    normals = np.asarray(surface_normals, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError(f'surface_points must have shape (N, 3), got {points.shape}')
    if len(points) == 0:
        raise ValueError('surface_points is empty, there is no surface to follow')
    if normals.shape != points.shape:
        raise ValueError(
            f'surface_normals must have the same shape as surface_points {points.shape}, '
            f'got {normals.shape}')
    if not (np.all(np.isfinite(points)) and np.all(np.isfinite(normals))):
        raise ValueError('surface_points and surface_normals must be finite (no NaN or infinity)')
    return points, normals


def check_waypoints(waypoints):
    """Return the waypoints as an (M, 3) float64 array, or raise ValueError naming the problem."""
    waypoint_array = np.asarray(waypoints, dtype=np.float64)
    if waypoint_array.ndim != 2 or waypoint_array.shape[1] != 3:
        raise ValueError(f'waypoints must have shape (M, 3), got {waypoint_array.shape}')
    if len(waypoint_array) < 2:
        raise ValueError(
            f'waypoints needs at least 2 points (a start and an end), got {len(waypoint_array)}')
    if not np.all(np.isfinite(waypoint_array)):
        raise ValueError('waypoints must be finite (no NaN or infinity)')
    return waypoint_array


class SurfaceFitter:
    """
    Local surface fits and projections on the processed surface (points and outward normals).

    Holds a cKDTree of the surface points. Nothing in it is modified after construction.
    """

    def __init__(self, surface_points, surface_normals, fit_radius_m):
        """Store the (N, 3) points (m) and unit normals, and build the KD-tree."""
        self.points = surface_points
        self.normals = surface_normals
        self.fit_radius_m = fit_radius_m
        self.tree = cKDTree(surface_points)

    def fit_at(self, query_point):
        """
        Return (mean point, unit normal) of the local surface fit at query_point (metres).

        The surface points within fit_radius_m are weighted with
        exp(-|p - q|^2 / (2 (r/2)^2)) (a Gaussian whose sigma is half the radius r). The mean point
        is the weighted mean of the points, the normal the weighted mean of their normals scaled
        to length 1. With fewer than MINIMUM_FIT_NEIGHBOURS points the radius is doubled and then
        quadrupled (this bridges holes); if that fails too, ValueError is raised.
        """
        for growth in FIT_RADIUS_GROWTH_FACTORS:
            radius = growth * self.fit_radius_m
            indices = np.asarray(self.tree.query_ball_point(query_point, radius), dtype=np.intp)
            if len(indices) < MINIMUM_FIT_NEIGHBOURS:
                continue
            neighbours = self.points[indices]
            offsets = neighbours - query_point
            squared_distances = np.einsum('ij,ij->i', offsets, offsets)
            weights = np.exp(-squared_distances / (2.0 * (radius / 2.0) ** 2))
            weight_sum = weights.sum()
            mean_point = weights @ neighbours / weight_sum
            summed_normal = weights @ self.normals[indices]
            normal_length = np.linalg.norm(summed_normal)
            if weight_sum <= 0.0 or normal_length < 1e-12:
                continue
            return mean_point, summed_normal / normal_length
        raise ValueError(
            f'fewer than {MINIMUM_FIT_NEIGHBOURS} surface points within '
            f'{FIT_RADIUS_GROWTH_FACTORS[-1] * self.fit_radius_m * 1000.0:.1f} mm of the point '
            f'{np.round(query_point, 4).tolist()}; the surface has a hole here')

    def distance_to_nearest_point_m(self, query_point):
        """Return the distance in metres from query_point to the nearest surface point."""
        distance, _ = self.tree.query(query_point)
        return float(distance)

    def project_onto_surface(self, query_point):
        """
        Return (point on the surface, unit outward normal there) for query_point (metres).

        Start at the nearest surface point p with normal n and move q onto its tangent plane:
        q = q - ((q - p) . n) n. Then, SURFACE_PROJECTION_ITERATIONS times, fit at q and move onto
        the fitted plane: q = q - ((q - mean) . n) n.
        """
        _, nearest_index = self.tree.query(query_point)
        nearest_point = self.points[nearest_index]
        nearest_normal = self.normals[nearest_index]
        moved_point = query_point - np.dot(query_point - nearest_point, nearest_normal) \
            * nearest_normal
        fitted_normal = nearest_normal
        for _ in range(SURFACE_PROJECTION_ITERATIONS):
            mean_point, fitted_normal = self.fit_at(moved_point)
            moved_point = moved_point - np.dot(moved_point - mean_point, fitted_normal) \
                * fitted_normal
        return moved_point, fitted_normal

    def project_along_view(self, start_point, view_direction, start_label):
        """
        Return the point where the line start_point + s * view_direction meets the surface.

        Take the surface point with the smallest distance to the line, start at its foot point on
        the line, then SURFACE_PROJECTION_ITERATIONS times fit at q and slide q along the view
        direction m onto the fitted plane (mean point, normal n):
            q = q + m ((mean - q) . n) / (m . n)
        which solves (q + s m - mean) . n = 0 for s. start_label names the leg (for example
        'waypoints 0 and 1') in the error that is raised when |m . n| falls below
        MINIMUM_VIEW_COSINE (the surface turns away).

        Why the error can happen: m is fixed per leg (it comes from the normals at the two
        clicks), so a wall or deep groove between two flat clicks is seen edge-on. The fix for the
        user is one more waypoint on the steep part: each shorter leg then gets its own m.
        """
        offsets = self.points - start_point
        along_line = offsets @ view_direction
        squared_distance_to_line = np.einsum('ij,ij->i', offsets, offsets) - along_line ** 2
        closest_index = int(np.argmin(squared_distance_to_line))
        moved_point = start_point + view_direction * along_line[closest_index]
        for _ in range(SURFACE_PROJECTION_ITERATIONS):
            mean_point, fitted_normal = self.fit_at(moved_point)
            view_cosine = float(view_direction @ fitted_normal)
            if abs(view_cosine) < MINIMUM_VIEW_COSINE:
                raise ValueError(
                    f'the surface turns away from the viewing direction between {start_label}: '
                    f'the surface there is much steeper than at the two clicks '
                    f'(cosine {view_cosine:.3f}, smallest accepted {MINIMUM_VIEW_COSINE}). '
                    f'Add a waypoint on the steep part between them.')
            moved_point = moved_point + view_direction \
                * (np.dot(mean_point - moved_point, fitted_normal) / view_cosine)
        return moved_point


def project_waypoints(fitter, waypoints, settings):
    """
    Return (projected waypoints (M, 3) in metres, their unit outward normals (M, 3)).

    Raises ValueError for a waypoint further than 4 fit radii from the surface (naming its index
    and the distance in mm), and for two consecutive projected waypoints closer than
    point_spacing_m (a double click, naming both indices).
    """
    maximum_distance_m = MAXIMUM_WAYPOINT_DISTANCE_IN_FIT_RADII * settings.fit_radius_m
    projected_points = np.zeros_like(waypoints)
    projected_normals = np.zeros_like(waypoints)
    for index, waypoint in enumerate(waypoints):
        distance_m = fitter.distance_to_nearest_point_m(waypoint)
        if distance_m > maximum_distance_m:
            raise ValueError(
                f'waypoint {index} is {distance_m * 1000.0:.1f} mm from the surface, further than '
                f'{maximum_distance_m * 1000.0:.1f} mm (4 fit radii); click on the surface')
        projected_points[index], projected_normals[index] = fitter.project_onto_surface(waypoint)
    for index in range(len(waypoints) - 1):
        gap_m = np.linalg.norm(projected_points[index + 1] - projected_points[index])
        if gap_m < settings.point_spacing_m:
            raise ValueError(
                f'waypoints {index} and {index + 1} are only {gap_m * 1000.0:.1f} mm apart, '
                f'closer than point_spacing_m {settings.point_spacing_m * 1000.0:.1f} mm '
                f'(a double click?)')
    return projected_points, projected_normals


def trace_dense_leg(fitter, start_point, end_point, start_normal, end_normal, leg_label):
    """
    Return the dense path from start_point to end_point (both on the surface) as (n, 3) metres.

    The straight line between the two points is cut into steps of at most DENSE_PATH_STEP_M, and
    every line point is moved along the viewing direction m = (na + nb) / |na + nb| onto the
    surface (see SurfaceFitter.project_along_view). Why along m and not to the nearest surface
    point: seen along m, the path is the straight line that was clicked. Snapping every point to
    the nearest surface point was measured to make the direction jump by up to 47 degrees (the
    points are 4 mm apart), and the closest-point projection bent the path by up to 15 mm on the
    ellipsoid. The first and last point are the waypoints themselves.
    """
    summed_normal = start_normal + end_normal
    summed_length = np.linalg.norm(summed_normal)
    if summed_length < MINIMUM_VIEW_SUM_LENGTH:
        raise ValueError(
            f'the surface normals at {leg_label} point in opposite directions '
            f'(length of their sum {summed_length:.2e}); no viewing direction can be found')
    view_direction = summed_normal / summed_length
    leg_length_m = np.linalg.norm(end_point - start_point)
    step_count = max(1, int(math.ceil(leg_length_m / DENSE_PATH_STEP_M - STEP_COUNT_TOLERANCE)))
    dense_points = np.zeros((step_count + 1, 3))
    for step in range(1, step_count):
        line_point = start_point + (end_point - start_point) * (step / step_count)
        dense_points[step] = fitter.project_along_view(line_point, view_direction, leg_label)
    dense_points[0] = start_point
    dense_points[-1] = end_point
    return dense_points


def build_dense_path(fitter, projected_waypoints, projected_normals):
    """
    Return (dense path (n, 3) in metres, dense index of every waypoint (M,)).

    The legs between consecutive waypoints are joined; the first point of every later leg is
    the last point of the leg before and is not repeated.
    """
    legs = []
    waypoint_indices = [0]
    point_count = 0
    for leg_index in range(len(projected_waypoints) - 1):
        leg_label = f'waypoints {leg_index} and {leg_index + 1}'
        leg_points = trace_dense_leg(
            fitter, projected_waypoints[leg_index], projected_waypoints[leg_index + 1],
            projected_normals[leg_index], projected_normals[leg_index + 1], leg_label)
        if leg_index > 0:
            leg_points = leg_points[1:]
        legs.append(leg_points)
        point_count += len(leg_points)
        # The last point of this leg is the next waypoint; index = number of points so far - 1.
        waypoint_indices.append(point_count - 1)
    return np.vstack(legs), np.array(waypoint_indices)


def arc_length_positions(points):
    """Return the cumulative length (m) along the polyline points, starting at 0, shape (n,)."""
    piece_lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(piece_lengths)])


def resample_path(dense_points, dense_arc_m, point_spacing_m):
    """
    Return (points (n, 3), arc positions (n,)) of the dense path cut into equal steps.

    The number of steps is ceil(length / point_spacing_m - 1e-9), at least 1, so no step is longer
    than point_spacing_m. Positions are linear interpolations in arc length; the first and last
    point are the ends of the dense path.
    """
    total_length_m = dense_arc_m[-1]
    step_count = max(1, int(math.ceil(total_length_m / point_spacing_m - STEP_COUNT_TOLERANCE)))
    arc_positions = np.linspace(0.0, total_length_m, step_count + 1)
    points = np.column_stack(
        [np.interp(arc_positions, dense_arc_m, dense_points[:, axis]) for axis in range(3)])
    return points, arc_positions


def compute_travel_directions(dense_points, dense_arc_m, arc_positions_m, window_m):
    """
    Return a (n, 3) array of travel directions (not unit length) at the given arc positions.

    The dense path is cut into pieces with unit direction d_k and length l_k. The sign of every
    d_k is made continuous: d_k is flipped when d_k . d_(k-1) < 0. Then all are flipped together
    if sum_k l_k (d_k . h_k) < 0, where h_k is the midpoint of piece k with z set to 0 (the
    direction away from the robot base); so the direction along a line points away from the base.
    At arc position t the result is the sum of overlap_k * d_k, where overlap_k is the length of
    piece k inside [t - w, t + w].
    Why: plain averaging of directions cancels at sharp turns and flips the probe. The image plane
    does not depend on which way the probe moves along a line, so the sign is free and can be
    chosen to agree with the direction so far; no corner then turns the probe by more than 90
    degrees, and going back along the same line needs no turn at all.
    """
    pieces = np.diff(dense_points, axis=0)
    lengths = np.linalg.norm(pieces, axis=1)
    usable = lengths > 1e-12
    pieces = pieces[usable]
    lengths = lengths[usable]
    directions = pieces / lengths[:, None]
    piece_starts = dense_arc_m[:-1][usable]
    piece_ends = dense_arc_m[1:][usable]
    midpoints = (dense_points[:-1][usable] + dense_points[1:][usable]) / 2.0

    for index in range(1, len(directions)):
        if directions[index] @ directions[index - 1] < 0.0:
            directions[index] = -directions[index]
    away_from_base = midpoints.copy()
    away_from_base[:, 2] = 0.0
    if np.sum(lengths * np.einsum('ij,ij->i', directions, away_from_base)) < 0.0:
        directions = -directions

    window_start = (arc_positions_m - window_m)[:, None]
    window_end = (arc_positions_m + window_m)[:, None]
    overlaps = np.clip(np.minimum(piece_ends[None, :], window_end)
                       - np.maximum(piece_starts[None, :], window_start), 0.0, None)
    return overlaps @ directions


def build_face_frame(inward_normal, travel_direction):
    """
    Return the probe axes (x, y, z) as three unit vectors, from the inward normal and travel.

    z is the inward normal. y is the travel direction without its part along z, scaled to
    length 1: y = t - (t . z) z. x = y cross z completes the right-handed frame (x cross y = z).
    Raises ValueError if the travel direction is (almost) parallel to z.
    """
    z_axis = inward_normal / np.linalg.norm(inward_normal)
    y_axis = travel_direction - np.dot(travel_direction, z_axis) * z_axis
    y_length = np.linalg.norm(y_axis)
    if y_length < MINIMUM_TRAVEL_LENGTH:
        raise ValueError(
            f'the travel direction {np.round(travel_direction, 6).tolist()} is parallel to the '
            f'surface normal; the probe frame is not defined')
    y_axis = y_axis / y_length
    x_axis = np.cross(y_axis, z_axis)
    return x_axis, y_axis, z_axis


def put_face_down(fitter, tip_point, x_axis, y_axis, z_axis, settings):
    """
    Lower the probe face (centred at tip_point, axes x, y, z) onto the surface; return FaceContact.

    The surface points within hypot(face_x / 2, face_y / 2) + 5 mm of the tip are given face
    coordinates u = (p - T) . x, v = (p - T) . y, w = (p - T) . z (metres). Points with
    |u| <= face_x / 2 and |v| <= face_y / 2 are under the face. The face first touches at the
    smallest w of these, w0; points with w <= w0 + contact_tolerance_m touch it. The support
    outline is the convex hull of (u, v) of the touching points; the margin of the face centre
    (0, 0) is its distance to the outline, positive inside, from the hull's facet equations
    a u + b v + c <= 0 (unit (a, b)): margin = min over facets of (-c).
    """
    half_x = settings.probe_face_size_m[0] / 2.0
    half_y = settings.probe_face_size_m[1] / 2.0
    search_radius_m = math.hypot(half_x, half_y) + FACE_SEARCH_MARGIN_M
    candidate_indices = np.asarray(
        fitter.tree.query_ball_point(tip_point, search_radius_m), dtype=np.intp)
    empty_points = np.zeros((0, 3))
    empty_uv = np.zeros((0, 2))
    if len(candidate_indices) == 0:
        return FaceContact(0, 0.0, empty_points, False, False, 0.0, 0.0, empty_uv)

    candidate_points = fitter.points[candidate_indices]
    offsets = candidate_points - tip_point
    face_u = offsets @ x_axis
    face_v = offsets @ y_axis
    face_w = offsets @ z_axis
    under_face = (np.abs(face_u) <= half_x) & (np.abs(face_v) <= half_y)
    under_count = int(under_face.sum())
    if under_count == 0:
        return FaceContact(0, 0.0, empty_points, False, False, 0.0, 0.0, empty_uv)

    lowest_height_m = float(face_w[under_face].min())
    touching = under_face & (face_w <= lowest_height_m + settings.contact_tolerance_m)
    touching_points = candidate_points[touching]
    touching_uv = np.column_stack([face_u[touching], face_v[touching]])
    centre_touches = bool(np.any(
        np.hypot(touching_uv[:, 0], touching_uv[:, 1]) <= settings.centre_contact_radius_m))

    outline_valid = False
    centre_margin_m = 0.0
    support_area_m2 = 0.0
    if len(touching_uv) >= 3:
        try:
            hull = ConvexHull(touching_uv)
        except (QhullError, ValueError):
            hull = None
        if hull is not None:
            outline_valid = True
            centre_margin_m = float(np.min(-hull.equations[:, 2]))
            support_area_m2 = float(hull.volume)   # in 2D, ConvexHull.volume is the area
    return FaceContact(under_count, lowest_height_m, touching_points, centre_touches,
                       outline_valid, centre_margin_m, support_area_m2, touching_uv)


def measure_gap_fraction(contact, settings):
    """
    Return the smallest gap fraction over both face axes, or None if no axis has both sides.

    Along a face axis through the centre, the touching points within gap_band_m of that axis are
    used: the gap runs from the nearest one on the negative side to the nearest one on the
    positive side; the fraction is that gap divided by the face size on that axis.
    """
    touching_u = contact.touching_uv_m[:, 0]
    touching_v = contact.touching_uv_m[:, 1]
    fractions = []
    for along, across, face_size_m in ((touching_u, touching_v, settings.probe_face_size_m[0]),
                                       (touching_v, touching_u, settings.probe_face_size_m[1])):
        near_axis = np.abs(across) <= settings.gap_band_m
        negative_side = along[near_axis & (along < 0.0)]
        positive_side = along[near_axis & (along > 0.0)]
        if len(negative_side) > 0 and len(positive_side) > 0:
            fractions.append((positive_side.min() - negative_side.max()) / face_size_m)
    return min(fractions) if fractions else None


def classify_contact(contact, settings):
    """
    Return (status, reason) of a pose from its last FaceContact, before the edge check.

    Order: nothing under the face (refused); outline only a line or point (refused, tips over);
    centre margin too small (refused, tips over); outline too small (refused, support area);
    centre does not touch: a bridgeable gap on some axis gives a warning, else refused (gap);
    otherwise ok.
    """
    if contact.under_count < 3:
        return STATUS_REFUSED, REASON_NO_SURFACE
    if not contact.outline_valid:
        return STATUS_REFUSED, REASON_TIPS_OVER
    if contact.centre_margin_m < settings.min_centre_margin_m:
        return STATUS_REFUSED, REASON_TIPS_OVER
    if contact.support_area_m2 < settings.min_support_area_m2:
        return STATUS_REFUSED, REASON_SUPPORT_AREA
    if not contact.centre_touches:
        gap_fraction = measure_gap_fraction(contact, settings)
        if gap_fraction is not None and gap_fraction <= settings.max_bridge_fraction:
            return STATUS_WARNING, REASON_BRIDGED
        return STATUS_REFUSED, REASON_GAP
    return STATUS_OK, ''


def place_probe_face(fitter, tip_point, inward_normal, travel_direction, settings):
    """
    Return (tip, x, y, z, FaceContact) of the probe face resting on the surface at tip_point.

    First the face is put down with the frame from the local fit (T and z kept when the centre
    touches: the local fit is more accurate there, a plane through all touching points leans
    towards the middle of the patch, measured up to 4.3 instead of 2.2 degrees on the cylinder).
    If the centre does not touch, the face is fitted to the contact: CONTACT_FIT_ITERATIONS
    times, a plane is fitted to the 3D touching points (least squares: the singular vector of the
    smallest singular value is its normal), turned to agree with z, and used as the new z; then
    the face is put down once more. The tip is T + w0 z, the face centre where it rests.
    """
    x_axis, y_axis, z_axis = build_face_frame(inward_normal, travel_direction)
    contact = put_face_down(fitter, tip_point, x_axis, y_axis, z_axis, settings)
    if contact.centre_touches:
        return tip_point, x_axis, y_axis, z_axis, contact

    for _ in range(CONTACT_FIT_ITERATIONS):
        if not contact.outline_valid:
            break
        centred = contact.touching_points_m - contact.touching_points_m.mean(axis=0)
        plane_normal = np.linalg.svd(centred, full_matrices=False)[2][-1]
        if plane_normal @ z_axis < 0.0:
            plane_normal = -plane_normal
        try:
            x_axis, y_axis, z_axis = build_face_frame(plane_normal, travel_direction)
        except ValueError:
            break
        contact = put_face_down(fitter, tip_point, x_axis, y_axis, z_axis, settings)
    if contact.under_count > 0:
        tip_point = tip_point + contact.lowest_height_m * z_axis
    return tip_point, x_axis, y_axis, z_axis, contact


def compute_scan_pose(fitter, edge_tree, path_point, travel_direction, settings):
    """
    Return (position, rotation, status, reason) of one scan pose near path_point (metres).

    The point is projected onto the surface (tip T and outward normal n, z = -n), the face is put
    down (place_probe_face) and its contact judged (classify_contact). Ok and warning poses use
    the tip and axes of the contact fit; a refused pose keeps T and the axes of the local fit. A
    pose that is not refused gets a warning when T is closer than reliable_edge_distance_m to an
    edge point. The position is tip - surface_offset_m * z: a positive offset lifts the pose off
    the surface. The status is worked out at contact depth, also when surface_offset_m lifts the
    path.
    """
    surface_point, surface_normal = fitter.project_onto_surface(path_point)
    tip_point, x_axis, y_axis, z_axis, contact = place_probe_face(
        fitter, surface_point, -surface_normal, travel_direction, settings)
    status, reason = classify_contact(contact, settings)
    if status == STATUS_REFUSED:
        # A refused pose keeps the point on the path and the axes of the local fit, not the
        # contact refit. At an inner corner the face first hits the wall, the refit lays it
        # against the wall and w0 is large and negative, so T + w0 z moved refused poses up to
        # 44 mm off the path (measured on the 40 mm step of the turns-away test: behind the first
        # click and in the air). The status does not change.
        tip_point = surface_point
        x_axis, y_axis, z_axis = build_face_frame(-surface_normal, travel_direction)
    if status != STATUS_REFUSED and edge_tree is not None:
        edge_distance_m, _ = edge_tree.query(surface_point)
        if edge_distance_m < settings.reliable_edge_distance_m:
            status = STATUS_WARNING
            reason = f'{reason}; {REASON_NEAR_EDGE}' if reason else REASON_NEAR_EDGE
    position = tip_point - settings.surface_offset_m * z_axis
    rotation = np.column_stack([x_axis, y_axis, z_axis])
    return position, rotation, status, reason


def pad_neighbour_lists(neighbour_lists):
    """Return an (n, longest) intp array of neighbour indices, shorter lists padded with -1."""
    longest = max(len(neighbour_list) for neighbour_list in neighbour_lists)
    padded = np.full((len(neighbour_lists), longest), -1, dtype=np.intp)
    for row, neighbour_list in enumerate(neighbour_lists):
        padded[row, :len(neighbour_list)] = neighbour_list
    return padded


def in_plane_axes(unit_normals):
    """
    Return two (n, 3) arrays of unit vectors that span the plane perpendicular to each normal.

    The first axis is normal x (1, 0, 0), or normal x (0, 1, 0) when |n_x| >= 0.9 (the first
    helper would be nearly parallel to the normal), scaled to length 1; the second is
    normal x first axis, which is a unit vector because both are unit and perpendicular.
    """
    helper_axes = np.zeros_like(unit_normals)
    helper_axes[:, 0] = 1.0
    nearly_along_x = np.abs(unit_normals[:, 0]) >= 0.9
    helper_axes[nearly_along_x] = [0.0, 1.0, 0.0]
    first_axes = np.cross(unit_normals, helper_axes)
    first_axes /= np.linalg.norm(first_axes, axis=1, keepdims=True)
    second_axes = np.cross(unit_normals, first_axes)
    return first_axes, second_axes


def largest_angular_gaps(points, normals, tree, chunk_slice, radius_m):
    """
    Return (largest_gaps_rad, neighbour_counts) for the points in chunk_slice, all rows at once.

    For each point of the chunk: the angles of its neighbours (within radius_m, not itself) around
    it in the plane perpendicular to its normal, sorted; the largest gap between neighbouring
    angles, including the wrap-around from the last angle back to the first one plus 2 pi.
    Padding and the point itself are set to +inf before the sort, so they end up behind the valid
    angles of each row and are ignored in the gaps.
    """
    chunk_points = points[chunk_slice]
    row_numbers = np.arange(chunk_slice.start, chunk_slice.start + len(chunk_points))
    padded = pad_neighbour_lists(tree.query_ball_point(chunk_points, radius_m))
    is_valid = (padded >= 0) & (padded != row_numbers[:, None])
    neighbour_counts = is_valid.sum(axis=1)

    chunk_normals = normals[chunk_slice]
    unit_normals = chunk_normals / np.linalg.norm(chunk_normals, axis=1, keepdims=True)
    axes_one, axes_two = in_plane_axes(unit_normals)
    offsets = points[np.where(is_valid, padded, 0)] - chunk_points[:, None, :]
    angles = np.arctan2(np.einsum('ijk,ik->ij', offsets, axes_two),
                        np.einsum('ijk,ik->ij', offsets, axes_one))
    angles = np.sort(np.where(is_valid, angles, np.inf), axis=1)

    # Inner gaps between neighbouring valid angles; the rest of each row (inf) counts as 0.
    is_sorted_valid = np.arange(angles.shape[1])[None, :] < neighbour_counts[:, None]
    finite_angles = np.where(is_sorted_valid, angles, 0.0)
    inner_gaps = np.where(is_sorted_valid[:, 1:], np.diff(finite_angles, axis=1), 0.0)
    # Wrap-around gap: first angle + 2 pi - last valid angle (rows without neighbours are
    # edge points anyway and get a harmless value).
    last_valid = np.take_along_axis(
        finite_angles, np.maximum(neighbour_counts - 1, 0)[:, None], axis=1)[:, 0]
    wrap_gaps = finite_angles[:, 0] + 2.0 * math.pi - last_valid
    return np.maximum(inner_gaps.max(axis=1, initial=0.0), wrap_gaps), neighbour_counts


def find_edge_points(surface_points, surface_normals, radius_m, min_gap_deg):
    """
    Return an (N,) bool array: True where a surface point lies at the edge of the seen surface.

    For each point, its neighbours within radius_m (not the point itself) are projected onto the
    plane perpendicular to the point's normal and sorted by angle around the point. The point is
    an edge point if the largest empty sector (including the wrap-around at 360 degrees) is wider
    than min_gap_deg, or if it has fewer than 3 neighbours.
    Measured on the four synthetic shapes with 1 mm noise: edge points lie within 4 mm of the
    true rim and no inner point is marked.
    Vectorised: there is no Python loop over the points for the geometry. The points are handled
    in chunks of EDGE_SEARCH_CHUNK_ROWS rows; per chunk the neighbour lists are padded to the
    longest one, and angles, sort and gaps are computed on whole arrays (see
    largest_angular_gaps). The result is identical to a plain loop over the points.
    """
    points, normals = check_surface_arrays(surface_points, surface_normals)
    check_positive_number('radius_m', radius_m)
    if not (isinstance(min_gap_deg, (int, float)) and 0.0 < min_gap_deg < 360.0):
        raise ValueError(f'min_gap_deg must be in (0, 360) degrees, got {min_gap_deg!r}')
    maximum_gap_rad = math.radians(min_gap_deg)
    tree = cKDTree(points)
    is_edge = np.zeros(len(points), dtype=bool)
    for chunk_start in range(0, len(points), EDGE_SEARCH_CHUNK_ROWS):
        chunk_slice = slice(chunk_start, min(chunk_start + EDGE_SEARCH_CHUNK_ROWS, len(points)))
        largest_gaps, neighbour_counts = largest_angular_gaps(
            points, normals, tree, chunk_slice, radius_m)
        is_edge[chunk_slice] = (largest_gaps > maximum_gap_rad) \
            | (neighbour_counts < MINIMUM_EDGE_NEIGHBOURS)
    return is_edge


def find_segment_indices(waypoint_arc_m, arc_positions_m):
    """Return for each arc position the index i of the leg (waypoints i and i+1) it lies on."""
    return np.searchsorted(waypoint_arc_m[1:-1], arc_positions_m, side='right')


def generate_scan_poses(surface_points, surface_normals, waypoints, settings):
    """
    Return a ScanPath: probe_tip poses that follow the surface through the clicked waypoints.

    surface_points and surface_normals are the (N, 3) output of process_surface_cloud (metres,
    panda_link0, unit normals pointing out of the object); waypoints is (M, 3), M >= 2, the clicked
    points in order. The result has an approach pose, the scan poses and a retreat pose; see
    ScanPath. Waypoints are never moved; poses that cannot be scanned are marked, not removed.
    The inputs are not modified and nothing is printed. Raises ValueError for unusable input,
    for a waypoint that is not on the surface, a double click, and a surface that turns away
    from the viewing direction (the viewing direction is fixed per leg, so a steep part between
    two flat clicks is seen edge-on; the message tells to add a waypoint on the steep part).
    """
    validate_settings(settings)
    points, normals = check_surface_arrays(surface_points, surface_normals)
    waypoint_array = check_waypoints(waypoints)
    fitter = SurfaceFitter(points, normals, settings.fit_radius_m)

    projected_waypoints, projected_normals = project_waypoints(fitter, waypoint_array, settings)
    dense_points, dense_waypoint_indices = build_dense_path(
        fitter, projected_waypoints, projected_normals)
    dense_arc_m = arc_length_positions(dense_points)
    path_points, arc_positions_m = resample_path(
        dense_points, dense_arc_m, settings.point_spacing_m)
    travel_directions = compute_travel_directions(
        dense_points, dense_arc_m, arc_positions_m, settings.direction_window_m)

    edge_mask = find_edge_points(
        points, normals, settings.edge_radius_m, settings.edge_min_gap_deg)
    edge_tree = cKDTree(points[edge_mask]) if np.any(edge_mask) else None

    scan_count = len(path_points)
    positions = np.zeros((scan_count + 2, 3))
    rotations = np.zeros((scan_count + 2, 3, 3))
    statuses = [STATUS_OK] * (scan_count + 2)
    reasons = [''] * (scan_count + 2)
    for scan_index in range(scan_count):
        pose_index = scan_index + 1
        positions[pose_index], rotations[pose_index], statuses[pose_index], \
            reasons[pose_index] = compute_scan_pose(
                fitter, edge_tree, path_points[scan_index], travel_directions[scan_index],
                settings)

    # Approach and retreat: the first and last scan pose, lifted along their -z.
    positions[0] = positions[1] - settings.approach_distance_m * rotations[1][:, 2]
    rotations[0] = rotations[1]
    positions[-1] = positions[-2] - settings.approach_distance_m * rotations[-2][:, 2]
    rotations[-1] = rotations[-2]

    segment_indices = np.zeros(scan_count + 2, dtype=int)
    segment_indices[1:-1] = find_segment_indices(
        dense_arc_m[dense_waypoint_indices], arc_positions_m)
    segment_indices[0] = 0
    segment_indices[-1] = len(waypoint_array) - 2
    return ScanPath(positions, rotations, tuple(statuses), tuple(reasons), segment_indices,
                    projected_waypoints)
