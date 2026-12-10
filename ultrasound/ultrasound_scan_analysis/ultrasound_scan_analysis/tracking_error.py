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
Error and deviation maths on arrays (numpy only, no ROS imports).

Two different things are measured:
    tracking error  = distance between the commanded and the actual probe tip at the same
                      instant. It says how well the controller followed its command.
    line deviation  = distance of the tip from the straight line through the scan poses.
                      It says how well the motion followed the path.

All positions are in metres in the base frame, times in seconds, angles in radians.
"""

from typing import List, Optional, Tuple

import numpy


def split_into_motions(times_s: numpy.ndarray,
                       commanded_joint_positions: numpy.ndarray,
                       speed_threshold_rad_s: float,
                       min_duration_s: float) -> List[Tuple[int, int]]:
    """
    Return the motions of a recording as (start, end) sample indices, both inclusive.

    times_s is (N,) and must be strictly increasing, commanded_joint_positions is (N, J).
    The commanded joint speed of sample i >= 1 is |q_i - q_(i-1)| / (t_i - t_(i-1)), with |.| the
    Euclidean norm over the joints. A sample is moving if its speed is above
    speed_threshold_rad_s. A motion is a maximal run of moving samples; its start is the rest
    sample just before the run, so each motion begins at rest. Motions shorter than
    min_duration_s (t_end - t_start) are dropped. A recording without motion gives [].
    """
    times_s = numpy.asarray(times_s, dtype=float)
    commanded_joint_positions = numpy.asarray(commanded_joint_positions, dtype=float)
    if commanded_joint_positions.shape[0] != times_s.shape[0]:
        raise ValueError('times_s and commanded_joint_positions have different lengths')
    time_steps = numpy.diff(times_s)
    if numpy.any(time_steps <= 0.0):
        raise ValueError('times_s must be strictly increasing')
    if times_s.shape[0] < 2:
        return []

    joint_steps = numpy.linalg.norm(numpy.diff(commanded_joint_positions, axis=0), axis=1)
    # moving[k] describes sample k + 1 (the step from sample k to sample k + 1).
    moving = (joint_steps / time_steps) > speed_threshold_rad_s

    motions = []
    step = 0
    while step < moving.shape[0]:
        if not moving[step]:
            step += 1
            continue
        run_first_step = step
        while step < moving.shape[0] and moving[step]:
            step += 1
        # The steps run_first_step .. step - 1 are moving, so the moving samples are
        # run_first_step + 1 .. step. The motion starts at the rest sample run_first_step.
        start_index = run_first_step
        end_index = step
        if times_s[end_index] - times_s[start_index] >= min_duration_s:
            motions.append((start_index, end_index))
    return motions


def position_errors_m(commanded_positions: numpy.ndarray,
                      actual_positions: numpy.ndarray) -> numpy.ndarray:
    """Return the Euclidean distance (N,) between commanded and actual positions, both (N, 3)."""
    difference = numpy.asarray(actual_positions) - numpy.asarray(commanded_positions)
    return numpy.linalg.norm(difference, axis=1)


def orientation_errors_rad(commanded_rotations: numpy.ndarray,
                           actual_rotations: numpy.ndarray) -> numpy.ndarray:
    """
    Return the angle (N,) of the rotation between commanded and actual rotations, both (N, 3, 3).

    The rotation from commanded to actual is R_c^T * R_a. Its angle follows from its trace:

        angle = arccos((trace(R_c^T * R_a) - 1) / 2)

    The argument is clipped to [-1, 1] so that rounding never gives NaN. (Near angle 0 the
    arccos is not very precise, about 1e-8 rad, which is far below anything measured here.)
    """
    relative_rotations = numpy.einsum('nji,njk->nik',
                                      numpy.asarray(commanded_rotations),
                                      numpy.asarray(actual_rotations))
    traces = numpy.einsum('nii->n', relative_rotations)
    return numpy.arccos(numpy.clip((traces - 1.0) / 2.0, -1.0, 1.0))


def rms_and_max(values: numpy.ndarray) -> Tuple[float, float]:
    """Return (root mean square, maximum) of values (N,). Empty input raises ValueError."""
    values = numpy.asarray(values, dtype=float)
    if values.size == 0:
        raise ValueError('rms_and_max needs at least one value, got an empty array')
    return float(numpy.sqrt(numpy.mean(values ** 2))), float(numpy.max(values))


def distance_to_polyline_m(points: numpy.ndarray, vertices: numpy.ndarray) -> numpy.ndarray:
    """
    Return the distance (N,) of each point (N, 3) to the polyline through vertices (M, 3).

    The distance is the minimum over all segments of the point-to-segment distance. For a
    segment from a to b and a point p, the closest point is a + s * (b - a) with

        s = clamp(((p - a) . (b - a)) / |b - a|^2, 0, 1)

    The clamp means that a point beyond an end of the segment is measured to the end vertex, not
    to the infinite line. Fewer than 2 vertices raise ValueError.
    """
    points = numpy.asarray(points, dtype=float)
    vertices = numpy.asarray(vertices, dtype=float)
    if vertices.shape[0] < 2:
        raise ValueError('a polyline needs at least 2 vertices')

    segment_starts = vertices[:-1]  # (S, 3)
    segment_vectors = vertices[1:] - vertices[:-1]  # (S, 3)
    squared_lengths = numpy.sum(segment_vectors ** 2, axis=1)  # (S,)
    # A zero-length segment is a single point; its dot product is 0 as well, so use s = 0.
    safe_squared_lengths = numpy.where(squared_lengths > 0.0, squared_lengths, 1.0)

    from_start = points[:, None, :] - segment_starts[None, :, :]  # (N, S, 3)
    fraction = numpy.sum(from_start * segment_vectors[None, :, :], axis=2) / safe_squared_lengths
    fraction = numpy.clip(fraction, 0.0, 1.0)  # (N, S)
    closest_points = segment_starts[None, :, :] + fraction[:, :, None] * segment_vectors[None]
    distances = numpy.linalg.norm(points[:, None, :] - closest_points, axis=2)  # (N, S)
    return numpy.min(distances, axis=1)


def find_scan_motion(motions: List[Tuple[int, int]],
                     commanded_positions: numpy.ndarray,
                     first_pose_position: numpy.ndarray,
                     last_pose_position: numpy.ndarray,
                     tolerance_m: float = 0.001) -> Optional[int]:
    """
    Return the index (in motions) of the scan motion, or None if there is none.

    The scan motion is part 3 of the scan path executor: it starts at pose 0 (where part 2
    ended) and ends at the last pose. It is the first motion whose commanded tip position at
    its start is within tolerance_m of the first pose, and at its end within tolerance_m of the
    last pose. commanded_positions is (N, 3), the pose positions are (3,).
    """
    commanded_positions = numpy.asarray(commanded_positions, dtype=float)
    first_pose_position = numpy.asarray(first_pose_position, dtype=float)
    last_pose_position = numpy.asarray(last_pose_position, dtype=float)
    for motion_index, (start_index, end_index) in enumerate(motions):
        start_distance = numpy.linalg.norm(commanded_positions[start_index] - first_pose_position)
        end_distance = numpy.linalg.norm(commanded_positions[end_index] - last_pose_position)
        if start_distance <= tolerance_m and end_distance <= tolerance_m:
            return motion_index
    return None
