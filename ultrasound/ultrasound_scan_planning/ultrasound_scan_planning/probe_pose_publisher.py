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
Node that publishes the pose of the probe tip in the robot base frame.

Where the data comes from: robot_state_publisher (or the simulation) publishes the whole
robot as a tree of coordinate frames on the topics /tf and /tf_static. This node looks up
one branch of that tree, panda_link0 -> probe_tip, and republishes it as a plain PoseStamped
on /scan/probe_pose. That gives a simple topic to log during experiments (for example with
`ros2 bag record` or `ros2 topic echo`). Slicer does not use this topic; it reads tf itself.

Start it with:
    ros2 run ultrasound_scan_planning probe_pose_publisher
and add `--ros-args -p use_sim_time:=true` when the MuJoCo simulation is running.
"""

import sys

from geometry_msgs.msg import PoseStamped
import rclpy
import rclpy.logging
from rclpy.node import Node
import rclpy.time
import tf2_ros
from ultrasound_scan_planning.pose_conversion import transform_to_pose_stamped


class ProbePosePublisher(Node):
    """Publish the pose of probe_tip_frame, expressed in base_frame, at a fixed rate."""

    def __init__(self):
        """Declare the parameters, create the tf listener, the publisher and the timer."""
        # A Node is the basic building block of a ROS 2 program: one process can contain
        # nodes, and each node has a name, parameters, publishers, subscribers, timers, ...
        # super().__init__ registers this node with the ROS graph under the name
        # 'probe_pose_publisher'. Other tools (ros2 node list, ros2 param) see it by that name.
        super().__init__('probe_pose_publisher')

        # Parameters are named settings that can be changed from the command line
        # (--ros-args -p publish_rate_hz:=5.0) or a launch file without editing the code.
        # declare_parameter says "this setting exists and has this default value"; ROS 2
        # refuses command-line values for parameters that were never declared.
        # The one exception is use_sim_time: rclpy declares it for every node itself.
        self.declare_parameter('base_frame', 'panda_link0')
        self.declare_parameter('probe_tip_frame', 'probe_tip')
        self.declare_parameter('publish_rate_hz', 30.0)

        # get_parameter returns the current value (default, or the override if one was given).
        self.base_frame = self.get_parameter('base_frame').value
        self.probe_tip_frame = self.get_parameter('probe_tip_frame').value
        publish_rate_hz = self.get_parameter('publish_rate_hz').value

        # A rate of zero would divide by zero below and a negative rate makes no sense, so
        # refuse to start. main() catches this ValueError and exits with code 1.
        if publish_rate_hz <= 0.0:
            # The node already exists at this point, so release it before giving up.
            self.destroy_node()
            raise ValueError(
                f'Parameter publish_rate_hz must be greater than 0, got {publish_rate_hz}')

        # A tf Buffer stores the transforms received over time. A TransformListener
        # subscribes to /tf, which carries moving frames, and /tf_static, which carries
        # frames that never move, and fills the Buffer with what it hears. We then ask the
        # Buffer questions with lookup_transform.
        # Passing `self` creates the listener's subscriptions on this node, so their
        # callbacks run in this node's rclpy.spin, together with the timer (Humble's default
        # spin_thread=False: no extra thread).
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # A publisher sends messages of one type on one topic. The topic name starts with /
        # so it is absolute: /scan/probe_pose no matter which namespace the node runs in.
        # The number 10 is the QoS (quality of service) queue depth: if a subscriber is slow,
        # up to 10 unsent messages are kept before the oldest is dropped. The default
        # reliability is "reliable" (messages are resent if lost), which suits logging.
        self.pose_publisher = self.create_publisher(PoseStamped, '/scan/probe_pose', 10)

        # A timer calls a function again and again at a fixed period (seconds) = 1 / rate.
        # NOTE on simulated time: when use_sim_time is true, this node's clock is the /clock
        # topic published by MuJoCo, not the wall clock. Timers follow that clock, so while
        # MuJoCo is paused (/clock stands still) the timer does not fire and nothing is
        # published. That is expected, not an error.
        self.timer = self.create_timer(1.0 / publish_rate_hz, self.publish_probe_pose)

    def publish_probe_pose(self):
        """Look up the latest probe tip transform and publish it as a PoseStamped."""
        try:
            # lookup_transform(target_frame, source_frame, time).
            # The target frame comes FIRST: the result is the pose of the second frame
            # (probe_tip_frame) expressed in the first frame (base_frame). Getting the order
            # wrong gives the inverse transform, which looks plausible but is wrong.
            # rclpy.time.Time() is time zero, which tf treats as "the latest transform
            # available" instead of "the transform at exactly this instant".
            transform_stamped = self.tf_buffer.lookup_transform(
                self.base_frame, self.probe_tip_frame, rclpy.time.Time())
        except tf2_ros.TransformException as error:
            # TransformException is the base class of LookupException (frame unknown, for
            # example the robot is not running yet), ConnectivityException (the two frames
            # are not in the same tree) and ExtrapolationException (no data for that time).
            # In all cases there is nothing valid to publish, so skip this tick.
            # throttle_duration_sec=5.0 limits the warning to once per 5 s, so a missing
            # robot does not flood the terminal at 30 lines per second.
            self.get_logger().warning(
                f'No transform from {self.probe_tip_frame} to {self.base_frame} yet: {error}',
                throttle_duration_sec=5.0)
            return

        # The conversion is in its own ROS-free module so it can be tested without ROS.
        self.pose_publisher.publish(transform_to_pose_stamped(transform_stamped))


def main(args=None):
    """Run the node until Ctrl+C and return the process exit code (0 ok, 1 bad parameter)."""
    # rclpy.init sets up the ROS 2 client library for this process (middleware connection,
    # parsing of the --ros-args arguments). It must be called before any node is created.
    rclpy.init(args=args)

    node = None
    exit_code = 0
    try:
        node = ProbePosePublisher()
        # spin keeps the process alive and runs the callbacks (here: the timer and the tf
        # subscriptions) as they become due. It returns only when shutdown is requested.
        rclpy.spin(node)
    except ValueError as error:
        # Bad parameter value (see the constructor). Log it and report failure to the shell.
        rclpy.logging.get_logger('probe_pose_publisher').error(str(error))
        exit_code = 1
    except KeyboardInterrupt:
        # Ctrl+C is the normal way to stop this node, so no error message.
        pass
    finally:
        # Release the node's ROS resources, then shut the client library down.
        # try_shutdown does nothing if shutdown already happened (for example after Ctrl+C),
        # which makes it safe to call here in every case.
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return exit_code


if __name__ == '__main__':
    # The console script generated from setup.py does sys.exit(main()); do the same when the
    # file is run directly with python3.
    sys.exit(main())
