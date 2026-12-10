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
Command-line tool that prints the tracking error report of a recorded scan run.

Usage: ros2 run ultrasound_scan_analysis tracking_error_report <bag_dir> [options]

Steps: read the bag, compute the probe tip pose for every commanded and every actual joint
sample with forward kinematics, split the recording into motions, and print for each motion the
position and orientation error (actual against commanded). If the bag holds the scan poses, also
print the line deviation of the scan motion. Offline tool, not a ROS node.
"""

import argparse
import csv
import sys
from typing import List, Optional, Tuple

import numpy

from ultrasound_scan_analysis.bag_reading import read_tracking_bag, RecordedRun
from ultrasound_scan_analysis.forward_kinematics import chain_from_urdf, KinematicChain
from ultrasound_scan_analysis.tracking_error import (
    distance_to_polyline_m, find_scan_motion, orientation_errors_rad, position_errors_m,
    rms_and_max, split_into_motions)

# Printed when neither the bag nor --urdf provides a URDF.
URDF_HELP_TEXT = (
    'xacro $(ros2 pkg prefix ultrasound_probe_description)/share/ultrasound_probe_description'
    '/urdf/panda_probe_sim.urdf.xacro -o probe.urdf`, then pass `--urdf probe.urdf`.')

# Distance in metres within which a motion start and end must match the first and last scan
# pose for the motion to count as the scan motion (see tracking_error.find_scan_motion).
SCAN_MOTION_TOLERANCE_M = 0.001


def _rotation_to_quaternion_xyzw(rotation: numpy.ndarray) -> Tuple[float, float, float, float]:
    """
    Return the unit quaternion (x, y, z, w) of a 3x3 rotation matrix.

    Uses the largest of the four candidates (w, x, y, z) as divisor, which keeps the division
    well conditioned. The sign is chosen so that the largest component is positive, which makes
    the printed value unique (q and -q are the same rotation).
    """
    trace = rotation[0, 0] + rotation[1, 1] + rotation[2, 2]
    if trace > 0.0:
        scale = 2.0 * numpy.sqrt(trace + 1.0)
        quaternion = [(rotation[2, 1] - rotation[1, 2]) / scale,
                      (rotation[0, 2] - rotation[2, 0]) / scale,
                      (rotation[1, 0] - rotation[0, 1]) / scale,
                      scale / 4.0]
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = 2.0 * numpy.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2])
        quaternion = [scale / 4.0,
                      (rotation[0, 1] + rotation[1, 0]) / scale,
                      (rotation[0, 2] + rotation[2, 0]) / scale,
                      (rotation[2, 1] - rotation[1, 2]) / scale]
    elif rotation[1, 1] > rotation[2, 2]:
        scale = 2.0 * numpy.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2])
        quaternion = [(rotation[0, 1] + rotation[1, 0]) / scale,
                      scale / 4.0,
                      (rotation[1, 2] + rotation[2, 1]) / scale,
                      (rotation[0, 2] - rotation[2, 0]) / scale]
    else:
        scale = 2.0 * numpy.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1])
        quaternion = [(rotation[0, 2] + rotation[2, 0]) / scale,
                      (rotation[1, 2] + rotation[2, 1]) / scale,
                      scale / 4.0,
                      (rotation[1, 0] - rotation[0, 1]) / scale]
    quaternion = numpy.array(quaternion)
    if quaternion[numpy.argmax(numpy.abs(quaternion))] < 0.0:
        quaternion = -quaternion
    return tuple(float(value) for value in quaternion)


def _tip_poses(chain: KinematicChain, joint_names: List[str],
               joint_positions: numpy.ndarray) -> Tuple[numpy.ndarray, numpy.ndarray]:
    """Return the tip positions (N, 3) and rotations (N, 3, 3) for joint_positions (N, J)."""
    sample_count = joint_positions.shape[0]
    positions = numpy.empty((sample_count, 3))
    rotations = numpy.empty((sample_count, 3, 3))
    for sample_index in range(sample_count):
        tip_transform = chain.tip_transform(
            dict(zip(joint_names, joint_positions[sample_index])))
        positions[sample_index] = tip_transform[:3, 3]
        rotations[sample_index] = tip_transform[:3, :3]
    return positions, rotations


def _format_pose_line(label: str, position_m: numpy.ndarray, rotation: numpy.ndarray) -> str:
    """Return one header line: label, position in mm and quaternion x y z w."""
    quaternion = _rotation_to_quaternion_xyzw(rotation)
    return (f'  {label:<16} position mm ({position_m[0] * 1000:.3f}, {position_m[1] * 1000:.3f}, '
            f'{position_m[2] * 1000:.3f})   quaternion xyzw ({quaternion[0]:.5f}, '
            f'{quaternion[1]:.5f}, {quaternion[2]:.5f}, {quaternion[3]:.5f})')


def _parse_arguments(argv: Optional[List[str]]) -> argparse.Namespace:
    """Parse the command line (see the module docstring)."""
    parser = argparse.ArgumentParser(
        description='Print the tracking error (commanded against actual probe tip) and the '
                    'line deviation of a recorded scan run.')
    parser.add_argument('bag_dir', help='bag directory made by record_tracking_run')
    parser.add_argument('--urdf', metavar='FILE', default=None,
                        help='URDF file to use instead of /robot_description from the bag')
    parser.add_argument('--base-link', default='panda_link0',
                        help='base frame of all positions (default panda_link0)')
    parser.add_argument('--tip-link', default='probe_tip',
                        help='link whose pose is measured (default probe_tip)')
    parser.add_argument('--speed-threshold', type=float, default=0.001,
                        help='commanded joint speed in rad/s above which the robot counts as '
                             'moving (default 0.001)')
    parser.add_argument('--min-motion-duration', type=float, default=0.1,
                        help='motions shorter than this many seconds are ignored (default 0.1)')
    parser.add_argument('--csv', metavar='FILE', default=None,
                        help='also write one row per sample to this file')
    return parser.parse_args(argv)


def _load_urdf_text(run: RecordedRun, urdf_path: Optional[str]) -> str:
    """Return the URDF text from the --urdf file, else from the bag. ValueError if neither."""
    if urdf_path is not None:
        with open(urdf_path, encoding='utf-8') as urdf_file:
            return urdf_file.read()
    if run.robot_description is not None:
        return run.robot_description
    raise ValueError('The bag has no /robot_description message and --urdf was not given. '
                     'Create a URDF file with `' + URDF_HELP_TEXT)


def _print_header(bag_dir: str, run: RecordedRun, commanded_positions: numpy.ndarray,
                  commanded_rotations: numpy.ndarray, actual_positions: numpy.ndarray,
                  actual_rotations: numpy.ndarray) -> None:
    """Print the bag summary and the three tip poses used for the checks."""
    sample_count = run.times_s.shape[0]
    print(f'Bag: {bag_dir}')
    print(f'Samples: {sample_count}   dropped (stamp not increasing): '
          f'{run.dropped_sample_count}')
    if sample_count >= 2:
        median_interval_ms = float(numpy.median(numpy.diff(run.times_s))) * 1000.0
        print(f'Median sample interval: {median_interval_ms:.3f} ms')
    else:
        print('Median sample interval: n/a (fewer than 2 samples)')
    print(f'Duration: {run.times_s[-1] - run.times_s[0]:.3f} s')
    print('Tip pose from forward kinematics (base frame):')
    print(_format_pose_line('first actual', actual_positions[0], actual_rotations[0]))
    print(_format_pose_line('last commanded', commanded_positions[-1], commanded_rotations[-1]))
    print(_format_pose_line('last actual', actual_positions[-1], actual_rotations[-1]))


def _print_motion_table(run: RecordedRun, motions: List[Tuple[int, int]],
                        position_errors: numpy.ndarray,
                        orientation_errors_deg: numpy.ndarray) -> None:
    """Print one row per motion: start, duration, position error and orientation error."""
    print()
    print('Motions (error = actual against commanded probe tip):')
    print(f'{"motion":>6} {"start_s":>9} {"duration_s":>10} {"pos_rms_mm":>10} {"pos_max_mm":>10} '
          f'{"ori_rms_deg":>11} {"ori_max_deg":>11}')
    if not motions:
        print('  no motion found')
        return
    for motion_index, (start_index, end_index) in enumerate(motions):
        motion_slice = slice(start_index, end_index + 1)
        position_rms_m, position_max_m = rms_and_max(position_errors[motion_slice])
        orientation_rms_deg, orientation_max_deg = rms_and_max(
            orientation_errors_deg[motion_slice])
        print(f'{motion_index:>6} {run.times_s[start_index] - run.times_s[0]:>9.3f} '
              f'{run.times_s[end_index] - run.times_s[start_index]:>10.3f} '
              f'{position_rms_m * 1000:>10.3f} {position_max_m * 1000:>10.3f} '
              f'{orientation_rms_deg:>11.4f} {orientation_max_deg:>11.4f}')


def _print_line_deviation(run: RecordedRun, motions: List[Tuple[int, int]],
                          commanded_positions: numpy.ndarray,
                          actual_positions: numpy.ndarray) -> None:
    """Find the scan motion and print its line deviation, or one line saying why not."""
    print()
    pose_positions = run.path_pose_positions
    if pose_positions is None or pose_positions.shape[0] < 2:
        print('Line deviation: no scan poses (at least 2) on /scan/path_poses in the bag.')
        return
    if run.distinct_path_pose_list_count > 1:
        print(f'WARNING: {run.distinct_path_pose_list_count} different pose lists were '
              'recorded on /scan/path_poses; the last one is used.')
    scan_motion_index = find_scan_motion(
        motions, commanded_positions, pose_positions[0], pose_positions[-1],
        SCAN_MOTION_TOLERANCE_M)
    if scan_motion_index is None:
        print('Line deviation: no motion runs from the first to the last scan pose '
              f'(tolerance {SCAN_MOTION_TOLERANCE_M * 1000:.1f} mm).')
        return
    start_index, end_index = motions[scan_motion_index]
    motion_slice = slice(start_index, end_index + 1)
    print(f'Scan motion: motion {scan_motion_index} '
          f'(line through {pose_positions.shape[0]} scan poses)')
    print('Line deviation (distance to the polyline through the scan poses):')
    for label, positions in (('commanded', commanded_positions), ('actual', actual_positions)):
        deviations = distance_to_polyline_m(positions[motion_slice], pose_positions)
        rms_m, max_m = rms_and_max(deviations)
        print(f'  {label:<10} rms {rms_m * 1000:.3f} mm   max {max_m * 1000:.3f} mm')


def _write_csv(csv_path: str, run: RecordedRun, commanded_positions: numpy.ndarray,
               actual_positions: numpy.ndarray, position_errors: numpy.ndarray,
               orientation_errors_deg: numpy.ndarray, motion_indices: numpy.ndarray) -> None:
    """Write one row per sample. time_s is relative to the first sample."""
    with open(csv_path, 'w', newline='', encoding='utf-8') as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(['time_s',
                         'commanded_x_m', 'commanded_y_m', 'commanded_z_m',
                         'actual_x_m', 'actual_y_m', 'actual_z_m',
                         'position_error_m', 'orientation_error_deg', 'motion_index'])
        for sample_index in range(run.times_s.shape[0]):
            writer.writerow([repr(float(run.times_s[sample_index] - run.times_s[0])),
                             *(repr(float(value)) for value in commanded_positions[sample_index]),
                             *(repr(float(value)) for value in actual_positions[sample_index]),
                             repr(float(position_errors[sample_index])),
                             repr(float(orientation_errors_deg[sample_index])),
                             int(motion_indices[sample_index])])


def _run_report(arguments: argparse.Namespace) -> None:
    """Do the whole report. Raises ValueError or OSError with a readable message on failure."""
    run = read_tracking_bag(arguments.bag_dir)
    chain = chain_from_urdf(_load_urdf_text(run, arguments.urdf),
                            arguments.base_link, arguments.tip_link)

    commanded_positions, commanded_rotations = _tip_poses(
        chain, run.joint_names, run.commanded_joint_positions)
    actual_positions, actual_rotations = _tip_poses(
        chain, run.joint_names, run.actual_joint_positions)
    position_errors = position_errors_m(commanded_positions, actual_positions)
    orientation_errors_deg = numpy.degrees(
        orientation_errors_rad(commanded_rotations, actual_rotations))
    motions = split_into_motions(run.times_s, run.commanded_joint_positions,
                                 arguments.speed_threshold, arguments.min_motion_duration)

    _print_header(arguments.bag_dir, run, commanded_positions, commanded_rotations,
                  actual_positions, actual_rotations)
    _print_motion_table(run, motions, position_errors, orientation_errors_deg)
    _print_line_deviation(run, motions, commanded_positions, actual_positions)

    if arguments.csv is not None:
        motion_indices = numpy.full(run.times_s.shape[0], -1, dtype=int)
        for motion_index, (start_index, end_index) in enumerate(motions):
            motion_indices[start_index:end_index + 1] = motion_index
        _write_csv(arguments.csv, run, commanded_positions, actual_positions, position_errors,
                   orientation_errors_deg, motion_indices)
        print()
        print(f'Wrote {run.times_s.shape[0]} samples to {arguments.csv}')


def main(argv: Optional[List[str]] = None) -> int:
    """Run the report. Return 0 on success, 1 after printing the message of a known error."""
    arguments = _parse_arguments(argv)
    try:
        _run_report(arguments)
    except (ValueError, OSError) as error:
        print(f'Error: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
