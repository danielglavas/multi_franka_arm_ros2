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
Command-line tool that records the topics of a scan run into a rosbag.

Usage: ros2 run ultrasound_scan_analysis record_tracking_run <output_bag_dir>

It is a thin wrapper around `ros2 bag record`, so that the topic list lives in one place
(bag_reading.RECORDED_TOPICS) and is the same one that the report reads. Stop the recording
with Ctrl+C. Keep bags outside the repository (for example in ~/ros2_ws_3/recordings/).
"""

import argparse
import os
import signal
import subprocess
import sys
from typing import List, Optional

from ultrasound_scan_analysis.bag_reading import RECORDED_TOPICS


def main(argv: Optional[List[str]] = None) -> int:
    """Record RECORDED_TOPICS into the given bag directory and return the exit code."""
    parser = argparse.ArgumentParser(
        description='Record the topics needed by tracking_error_report into a rosbag. '
                    'Stop with Ctrl+C.')
    parser.add_argument('output_bag_dir', help='directory of the new bag (must not exist yet)')
    arguments = parser.parse_args(argv)

    output_bag_dir = os.path.expanduser(arguments.output_bag_dir)
    if os.path.exists(output_bag_dir):
        print(f'Refusing to record: {output_bag_dir} already exists. '
              'Choose a new directory name.', file=sys.stderr)
        return 1

    print('Recording these topics:')
    for topic in RECORDED_TOPICS:
        print(f'  {topic}')
    print('Start the bag before sending /scan/path_poses. Stop with Ctrl+C.')

    command = ['ros2', 'bag', 'record', '-o', output_bag_dir, *RECORDED_TOPICS]
    # Ctrl+C sends SIGINT to the whole foreground process group, so `ros2 bag record` gets it
    # directly and closes the bag properly. Python would raise KeyboardInterrupt here, and
    # subprocess.run would then kill the child at once, which can leave a bag without its
    # metadata. So this process swallows SIGINT for the time the child runs, and only waits.
    # (A custom handler, not SIG_IGN: the child resets custom handlers on start, but it would
    # inherit "ignore".)
    previous_handler = signal.signal(signal.SIGINT, lambda signal_number, frame: None)
    try:
        completed = subprocess.run(command)
    except FileNotFoundError:
        print('Cannot start `ros2`. Source the ROS environment first '
              '(source ~/start_env.sh).', file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGINT, previous_handler)
    return completed.returncode


if __name__ == '__main__':
    sys.exit(main())
