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
Tests of the tracking_error_report command-line tool (its main function).

A synthetic bag with a two-joint planar robot is written, with one motion in which the actual
joint 1 is 0.01 rad ahead of the commanded one. The report must give the position error that
the test works out independently with KinematicChain.
"""

import csv
import math
import re

from bag_test_helpers import make_controller_state, make_pose_array, write_bag
import numpy

from ultrasound_scan_analysis.forward_kinematics import chain_from_urdf
from ultrasound_scan_analysis.tracking_error_report import main

# Two revolute joints about z, links of 1.0 m and 0.5 m along x, and a fixed tip.
PLANAR_URDF = """<?xml version="1.0"?>
<robot name="planar">
  <link name="base"/>
  <link name="link1"/>
  <link name="link2"/>
  <link name="tip"/>
  <joint name="joint1" type="revolute">
    <parent link="base"/><child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/>
    <origin xyz="1.0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
  <joint name="tip_joint" type="fixed">
    <parent link="link2"/><child link="tip"/>
    <origin xyz="0.5 0 0" rpy="0 0 0"/>
  </joint>
</robot>
"""

JOINT_NAMES = ['joint1', 'joint2']
JOINT_1_OFFSET_RAD = 0.01
REST_SAMPLES = 50
RAMP_SAMPLES = 100
FIRST_STAMP_S = 100.0
TABLE_ROW_PATTERN = re.compile(r'^\s*\d+(\s+-?[\d.]+){6}\s*$')


def make_run_samples():
    """
    Return commanded (N, 2) and actual (N, 2) joint arrays at 100 Hz.

    Samples 0 to 50 at rest, a cosine ramp over the 100 samples 51 to 150 (joint 1 by 1.0 rad,
    joint 2 by 0.5 rad), then 50 samples at rest. The motion therefore runs from sample 50 (the
    last rest sample, at 0.5 s) to sample 150 (1.0 s later). actual = commanded + 0.01 rad on
    joint 1.
    """
    ramp_fraction = numpy.concatenate([
        numpy.zeros(REST_SAMPLES + 1),
        (1 - numpy.cos(math.pi * numpy.arange(1, RAMP_SAMPLES + 1) / RAMP_SAMPLES)) / 2,
        numpy.ones(REST_SAMPLES)])
    commanded = numpy.column_stack([1.0 * ramp_fraction, 0.5 * ramp_fraction])
    actual = commanded + numpy.array([JOINT_1_OFFSET_RAD, 0.0])
    return commanded, actual


def write_synthetic_bag(bag_dir, with_description=True, pose_arrays=()):
    """Write the synthetic run as a bag and return the commanded and actual joint arrays."""
    commanded, actual = make_run_samples()
    states = [make_controller_state(FIRST_STAMP_S + index * 0.01, JOINT_NAMES,
                                    commanded[index], actual[index])
              for index in range(commanded.shape[0])]
    write_bag(bag_dir, states, robot_description=PLANAR_URDF if with_description else None,
              pose_arrays=pose_arrays)
    return commanded, actual


def expected_motion_position_errors_mm(commanded, actual):
    """Work out the tip position error of the motion samples with KinematicChain (in mm)."""
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    motion_samples = range(REST_SAMPLES, REST_SAMPLES + RAMP_SAMPLES + 1)
    errors = []
    for index in motion_samples:
        commanded_tip = chain.tip_transform(dict(zip(JOINT_NAMES, commanded[index])))[:3, 3]
        actual_tip = chain.tip_transform(dict(zip(JOINT_NAMES, actual[index])))[:3, 3]
        errors.append(numpy.linalg.norm(actual_tip - commanded_tip) * 1000.0)
    return numpy.array(errors)


def find_table_rows(output):
    """Return the motion table rows of the report output as lists of floats."""
    return [[float(token) for token in line.split()]
            for line in output.splitlines() if TABLE_ROW_PATTERN.match(line)]


def test_report_prints_one_motion_with_the_expected_position_error(tmp_path, capsys):
    """One motion; its position error RMS and max equal the independently computed ones."""
    bag_dir = tmp_path / 'bag'
    commanded, actual = write_synthetic_bag(bag_dir)

    exit_code = main([str(bag_dir), '--base-link', 'base', '--tip-link', 'tip'])
    output = capsys.readouterr().out

    assert exit_code == 0
    rows = find_table_rows(output)
    assert len(rows) == 1
    motion_index, start_s, duration_s, rms_mm, max_mm = rows[0][:5]
    expected_errors_mm = numpy.array(expected_motion_position_errors_mm(commanded, actual))
    assert motion_index == 0
    assert start_s == 0.5
    assert duration_s == 1.0
    # The report prints three decimals, so allow half of the last printed digit.
    assert abs(rms_mm - math.sqrt(numpy.mean(expected_errors_mm ** 2))) <= 0.0006
    assert abs(max_mm - numpy.max(expected_errors_mm)) <= 0.0006
    # A real error was measured (about 0.01 rad * 1.4 m = 14 mm), not an accidental zero.
    assert max_mm > 5.0
    assert 'Samples: 201' in output


def test_report_line_deviation_of_the_scan_motion(tmp_path, capsys):
    """
    The scan poses are the commanded tip at the start and end of the motion.

    The tip moves along a curve between them, so the commanded line deviation is its largest
    distance to the straight segment between the two poses. The test works that out with a
    separate formula (cross product in the plane) and compares it with the printed maximum.
    """
    commanded, actual = make_run_samples()
    chain = chain_from_urdf(PLANAR_URDF, 'base', 'tip')
    first_tip = chain.tip_transform(dict(zip(JOINT_NAMES, commanded[REST_SAMPLES])))[:3, 3]
    last_tip = chain.tip_transform(
        dict(zip(JOINT_NAMES, commanded[REST_SAMPLES + RAMP_SAMPLES])))[:3, 3]
    bag_dir = tmp_path / 'bag'
    write_synthetic_bag(bag_dir, pose_arrays=[make_pose_array([first_tip, last_tip])])

    exit_code = main([str(bag_dir), '--base-link', 'base', '--tip-link', 'tip'])
    output = capsys.readouterr().out

    assert exit_code == 0
    assert 'Scan motion: motion 0' in output
    commanded_line = next(line for line in output.splitlines()
                          if line.strip().startswith('commanded'))
    printed_max_mm = float(commanded_line.split()[-2])
    direction = (last_tip - first_tip) / numpy.linalg.norm(last_tip - first_tip)
    distances_mm = []
    for index in range(REST_SAMPLES, REST_SAMPLES + RAMP_SAMPLES + 1):
        tip = chain.tip_transform(dict(zip(JOINT_NAMES, commanded[index])))[:3, 3]
        # In the plane z = 0 the distance to the infinite line is |cross product z|. The curve
        # stays between the end points, so the clamping to the segment never matters here.
        distances_mm.append(abs(numpy.cross(direction, tip - first_tip)[2]) * 1000.0)
    assert printed_max_mm > 1.0
    assert abs(printed_max_mm - max(distances_mm)) <= 0.0006


def test_report_without_urdf_in_bag_or_argument_fails_with_help(tmp_path, capsys):
    """No /robot_description and no --urdf: exit code 1 and a hint that mentions --urdf."""
    bag_dir = tmp_path / 'bag'
    write_synthetic_bag(bag_dir, with_description=False)

    exit_code = main([str(bag_dir), '--base-link', 'base', '--tip-link', 'tip'])
    captured = capsys.readouterr()

    assert exit_code == 1
    assert '--urdf' in captured.out + captured.err


def test_report_uses_urdf_file_when_bag_has_none(tmp_path, capsys):
    """--urdf FILE replaces the missing /robot_description."""
    bag_dir = tmp_path / 'bag'
    write_synthetic_bag(bag_dir, with_description=False)
    urdf_file = tmp_path / 'planar.urdf'
    urdf_file.write_text(PLANAR_URDF, encoding='utf-8')

    exit_code = main([str(bag_dir), '--urdf', str(urdf_file),
                      '--base-link', 'base', '--tip-link', 'tip'])

    assert exit_code == 0
    assert len(find_table_rows(capsys.readouterr().out)) == 1


def test_report_csv_has_header_and_one_row_per_sample(tmp_path, capsys):
    """--csv writes a header row and N sample rows, with the motion index set in the motion."""
    bag_dir = tmp_path / 'bag'
    write_synthetic_bag(bag_dir)
    csv_file = tmp_path / 'samples.csv'

    exit_code = main([str(bag_dir), '--base-link', 'base', '--tip-link', 'tip',
                      '--csv', str(csv_file)])
    capsys.readouterr()

    assert exit_code == 0
    with open(csv_file, newline='', encoding='utf-8') as opened_csv:
        rows = list(csv.reader(opened_csv))
    assert rows[0] == ['time_s',
                       'commanded_x_m', 'commanded_y_m', 'commanded_z_m',
                       'actual_x_m', 'actual_y_m', 'actual_z_m',
                       'position_error_m', 'orientation_error_deg', 'motion_index']
    assert len(rows) == 1 + 201
    motion_indices = [int(row[-1]) for row in rows[1:]]
    assert motion_indices[0] == -1
    assert motion_indices[REST_SAMPLES] == 0
    assert motion_indices[-1] == -1


def test_report_with_missing_bag_exits_with_one(tmp_path, capsys):
    """A bag path that does not exist gives exit code 1 and a message, not a traceback."""
    exit_code = main([str(tmp_path / 'no_such_bag')])
    captured = capsys.readouterr()

    assert exit_code == 1
    assert 'no_such_bag' in captured.err
