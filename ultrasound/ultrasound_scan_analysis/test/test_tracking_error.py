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
Tests of tracking_error.

Every test uses data with a known answer: ramps of known length, constant offsets, rotations of
a known angle and a polyline with points at known distances.
"""

import math

import numpy
import pytest

from ultrasound_scan_analysis.tracking_error import (
    distance_to_polyline_m, find_scan_motion, orientation_errors_rad, position_errors_m,
    rms_and_max, split_into_motions)

SAMPLE_PERIOD_S = 0.01


def make_signal(segments):
    """
    Build times (N,) and one joint (N, 1) at 100 Hz from a list of segments.

    A segment is ('rest', seconds) or ('ramp', seconds, height). A ramp is a cosine ramp
    q = q_start + height * (1 - cos(pi * s)) / 2 with s going from 0 to 1, so the speed is zero
    at both ends and the ramp is smooth.
    """
    values = [0.0]
    for segment in segments:
        step_count = round(segment[1] / SAMPLE_PERIOD_S)
        start_value = values[-1]
        for step in range(1, step_count + 1):
            if segment[0] == 'rest':
                values.append(start_value)
            else:
                fraction = step / step_count
                values.append(start_value + segment[2] * (1 - math.cos(math.pi * fraction)) / 2)
    values = numpy.array(values).reshape(-1, 1)
    times = numpy.arange(values.shape[0]) * SAMPLE_PERIOD_S
    return times, values


def test_split_finds_two_motions_with_their_durations():
    """Two ramps of 1.0 s and 2.0 s give two motions of those durations (within 0.02 s)."""
    times, values = make_signal([('rest', 0.5), ('ramp', 1.0, 1.0), ('rest', 0.3),
                                 ('ramp', 2.0, -0.5), ('rest', 0.5)])
    motions = split_into_motions(times, values, 0.001, 0.1)
    assert len(motions) == 2
    durations = [times[end] - times[start] for start, end in motions]
    assert durations[0] == pytest.approx(1.0, abs=0.02)
    assert durations[1] == pytest.approx(2.0, abs=0.02)
    # Each motion begins at rest: the first sample of a motion does not move.
    assert times[motions[0][0]] == pytest.approx(0.5, abs=0.02)


def test_split_drops_motion_shorter_than_minimum_duration():
    """A 0.05 s ramp is dropped when min_duration_s is 0.1."""
    times, values = make_signal([('rest', 0.5), ('ramp', 0.05, 1.0), ('rest', 0.5)])
    assert split_into_motions(times, values, 0.001, 0.1) == []


def test_split_constant_signal_has_no_motion():
    """A recording at rest gives an empty list."""
    times, values = make_signal([('rest', 1.0)])
    assert split_into_motions(times, values, 0.001, 0.1) == []


def test_split_motion_that_runs_to_the_end_of_the_recording():
    """A ramp that is still moving at the last sample ends at the last index."""
    times, values = make_signal([('rest', 0.5), ('ramp', 1.0, 1.0)])
    motions = split_into_motions(times, values, 0.001, 0.1)
    assert motions == [(50, 150)]


@pytest.mark.parametrize('bad_times', [[0.0, 0.1, 0.1], [0.0, 0.2, 0.1]])
def test_split_rejects_times_that_do_not_increase(bad_times):
    """Equal or decreasing times raise ValueError."""
    with pytest.raises(ValueError):
        split_into_motions(numpy.array(bad_times), numpy.zeros((3, 1)), 0.001, 0.1)


def test_position_errors_constant_offset():
    """A 3 mm offset along z gives RMS = max = 0.003 m."""
    commanded = numpy.random.default_rng(1).uniform(-1, 1, size=(20, 3))
    errors = position_errors_m(commanded, commanded + numpy.array([0.0, 0.0, 0.003]))
    rms, maximum = rms_and_max(errors)
    assert rms == pytest.approx(0.003, abs=1e-12)
    assert maximum == pytest.approx(0.003, abs=1e-12)


def test_rms_and_max_of_two_values():
    """RMS of [0.003, 0.004] is sqrt((9e-6 + 16e-6) / 2) = 0.0035355."""
    rms, maximum = rms_and_max(numpy.array([0.003, 0.004]))
    assert rms == pytest.approx(0.0035355, abs=1e-7)
    assert maximum == 0.004


def test_rms_and_max_empty_raises():
    """An empty array has no RMS, so ValueError."""
    with pytest.raises(ValueError):
        rms_and_max(numpy.array([]))


def rotation_about_x(angle):
    """Return the rotation matrix about x, written out."""
    return numpy.array([[1, 0, 0],
                        [0, math.cos(angle), -math.sin(angle)],
                        [0, math.sin(angle), math.cos(angle)]])


def test_orientation_error_of_two_degrees():
    """Identity against a 2 degree rotation about x gives 2 degrees."""
    identity = numpy.eye(3)[None]
    rotated = rotation_about_x(math.radians(2.0))[None]
    error = orientation_errors_rad(identity, rotated)
    assert math.degrees(error[0]) == pytest.approx(2.0, abs=1e-9)


def test_orientation_error_identity_is_zero():
    """Identity against identity gives exactly 0."""
    identity = numpy.eye(3)[None]
    assert orientation_errors_rad(identity, identity)[0] == 0.0


def test_orientation_error_of_half_turn_is_pi_without_nan():
    """A rotation of pi has trace -1; rounding must not push arccos out of range."""
    half_turn = rotation_about_x(math.pi)[None]
    error = orientation_errors_rad(numpy.eye(3)[None], half_turn)
    assert not numpy.isnan(error[0])
    assert error[0] == pytest.approx(math.pi, abs=1e-7)


L_SHAPED_POLYLINE = numpy.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0]])


@pytest.mark.parametrize('point, expected_distance', [
    ((0.5, 0.2, 0.0), 0.2),                # beside the first segment
    ((1.3, 0.5, 0.0), 0.3),                # beside the second segment
    ((-0.1, 0.0, 0.0), 0.1),               # beyond the start: to the end vertex
    ((1.2, 1.2, 0.0), math.sqrt(0.08)),    # beyond the end: to the end vertex (1, 1)
])
def test_distance_to_polyline(point, expected_distance):
    """Distances to the L-shaped polyline are worked out on paper."""
    distance = distance_to_polyline_m(numpy.array([point]), L_SHAPED_POLYLINE)
    assert distance[0] == pytest.approx(expected_distance, abs=1e-12)


def test_distance_to_polyline_needs_two_vertices():
    """One vertex is not a line."""
    with pytest.raises(ValueError):
        distance_to_polyline_m(numpy.zeros((1, 3)), numpy.zeros((1, 3)))


def test_find_scan_motion_returns_the_matching_motion():
    """Only motion 1 runs from the first pose to the last pose."""
    first_pose = numpy.array([0.5, -0.1, 0.2])
    last_pose = numpy.array([0.5, 0.1, 0.2])
    commanded = numpy.zeros((10, 3))
    commanded[0:3] = [0.3, 0.0, 0.4]   # motion 0: from somewhere to ...
    commanded[3] = first_pose          # ... the first pose (an approach)
    commanded[4] = first_pose          # motion 1 starts at the first pose
    commanded[8] = last_pose           # and ends at the last pose
    motions = [(0, 3), (4, 8)]
    assert find_scan_motion(motions, commanded, first_pose, last_pose) == 1


def test_find_scan_motion_returns_none_without_match():
    """No motion starts at the first pose and ends at the last pose."""
    first_pose = numpy.array([0.5, -0.1, 0.2])
    last_pose = numpy.array([0.5, 0.1, 0.2])
    commanded = numpy.zeros((10, 3))
    assert find_scan_motion([(0, 3), (4, 8)], commanded, first_pose, last_pose) is None
    assert find_scan_motion([], commanded, first_pose, last_pose) is None
