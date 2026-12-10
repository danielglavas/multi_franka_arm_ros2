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
Tests of bag_reading.read_tracking_bag.

Each test writes a small bag in a temporary directory with rosbag2_py.SequentialWriter (see
bag_test_helpers.py) and reads it back.
"""

from bag_test_helpers import make_controller_state, make_pose_array, write_bag
import numpy
import pytest

from ultrasound_scan_analysis.bag_reading import read_tracking_bag

JOINT_NAMES = ['joint_a', 'joint_b']
STAMPS_S = [10.0, 10.01, 10.02, 10.03, 10.04]
COMMANDED = [[0.1 * k, -0.2 * k] for k in range(5)]
ACTUAL = [[0.1 * k + 0.001, -0.2 * k - 0.002] for k in range(5)]


def make_states(stamps=STAMPS_S, commanded=COMMANDED, actual=ACTUAL):
    """Build one controller state message per stamp."""
    return [make_controller_state(stamp, JOINT_NAMES, command, measured)
            for stamp, command, measured in zip(stamps, commanded, actual)]


def test_reads_arrays_times_urdf_and_poses(tmp_path):
    """Everything written comes back; times come from the stamps, not the write times."""
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, make_states(), robot_description='<robot name="r"/>',
              pose_arrays=[make_pose_array([(0.5, -0.1, 0.2), (0.5, 0.1, 0.2)])])
    run = read_tracking_bag(bag_dir)

    assert run.joint_names == JOINT_NAMES
    assert numpy.allclose(run.times_s, STAMPS_S, atol=1e-9)
    assert numpy.allclose(run.commanded_joint_positions, COMMANDED)
    assert numpy.allclose(run.actual_joint_positions, ACTUAL)
    assert run.robot_description == '<robot name="r"/>'
    assert numpy.allclose(run.path_pose_positions, [[0.5, -0.1, 0.2], [0.5, 0.1, 0.2]])
    assert run.dropped_sample_count == 0
    assert run.distinct_path_pose_list_count == 1


def test_duplicate_stamp_is_dropped_and_counted(tmp_path):
    """A message whose stamp equals the previous one is dropped."""
    stamps = [10.0, 10.01, 10.01, 10.02, 10.03]
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, make_states(stamps=stamps))
    run = read_tracking_bag(bag_dir)

    assert run.dropped_sample_count == 1
    assert numpy.allclose(run.times_s, [10.0, 10.01, 10.02, 10.03], atol=1e-9)
    # The kept sample at 10.01 is the first one (index 1), not the duplicate (index 2).
    assert numpy.allclose(run.commanded_joint_positions[1], COMMANDED[1])


def test_missing_optional_topics_give_none(tmp_path):
    """Without /robot_description and /scan/path_poses the two fields are None."""
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, make_states())
    run = read_tracking_bag(bag_dir)

    assert run.robot_description is None
    assert run.path_pose_positions is None
    assert run.distinct_path_pose_list_count == 0


def test_last_of_several_pose_lists_is_used_and_counted(tmp_path):
    """Two different lists: the second is returned and the count is 2."""
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, make_states(),
              pose_arrays=[make_pose_array([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]),
                           make_pose_array([(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)])])
    run = read_tracking_bag(bag_dir)

    assert numpy.allclose(run.path_pose_positions, [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]])
    assert run.distinct_path_pose_list_count == 2


def test_no_controller_state_topic_raises_and_names_the_topic(tmp_path):
    """A bag without controller_state is refused, naming the topic."""
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, [], robot_description='<robot name="r"/>')
    with pytest.raises(ValueError, match='controller_state'):
        read_tracking_bag(bag_dir)


def test_changing_joint_names_raises(tmp_path):
    """joint_names must be the same in every message."""
    states = make_states()
    states[3].joint_names = ['joint_a', 'joint_c']
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, states)
    with pytest.raises(ValueError, match='joint_names'):
        read_tracking_bag(bag_dir)


def test_empty_reference_positions_raises_and_names_the_field(tmp_path):
    """An empty reference.positions field is named in the error."""
    states = make_states()
    states[2].reference.positions = []
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, states)
    with pytest.raises(ValueError, match=r'reference\.positions.*empty'):
        read_tracking_bag(bag_dir)


def test_wrong_length_feedback_positions_raises_and_names_the_field(tmp_path):
    """A feedback.positions field of the wrong length is named in the error."""
    states = make_states()
    states[1].feedback.positions = [0.0, 0.0, 0.0]
    bag_dir = tmp_path / 'bag'
    write_bag(bag_dir, states)
    with pytest.raises(ValueError, match=r'feedback\.positions'):
        read_tracking_bag(bag_dir)


def test_missing_bag_directory_raises(tmp_path):
    """A path that does not exist raises ValueError."""
    with pytest.raises(ValueError, match='does not exist'):
        read_tracking_bag(tmp_path / 'no_such_bag')
