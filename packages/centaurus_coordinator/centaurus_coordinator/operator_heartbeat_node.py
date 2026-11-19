# Copyright 2026 CENTAURUS team, ENIT Tarbes (EPS Autumn 2026)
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
ROS 2 node operator_heartbeat: proves to task_server that the operator link is alive (SR-5).

Owner role: coordinator / sequencer (Hof). Decision: ADR-008 (SR-5 option 2, 18 Nov 2026).

What it does:
    Runs on the OPERATOR machine (team laptop) and publishes Heartbeat(seq + 1) at
    task.heartbeat_rate_hz (10 Hz) on centaurus.operator_heartbeat_topic. task_server watches it:
    older than task.operator_heartbeat_timeout_s (0.5 s) -> STOP with manual reset, and no task
    is accepted while it is missing. With every other node on the Ridgeback PC this is the only
    message that crosses the Wi-Fi from the operator to the robot all the time, so it is what
    notices a lost operator link (laptop crash, laptop Wi-Fi, router, DDS discovery).

Start on the operator machine (same parameter file as the robot, ROS_DOMAIN_ID of the session):
    ros2 run centaurus_coordinator operator_heartbeat --ros-args --params-file common.yaml
In the Digital Twin it runs next to the sim; without it nothing moves (fail-safe).

Node interfaces (names are parameters; never hard-coded):
    Publisher      centaurus.operator_heartbeat_topic  centaurus_interfaces/msg/Heartbeat
                   (/centaurus/operator_heartbeat), QoS BEST EFFORT, depth 1

Called by: the operator (console script 'operator_heartbeat').
Calls: nothing.

Deliberately NOT done here: no commands, no status display, no automatic restart of anything.

Units: Hz, s.
"""

from centaurus_interfaces.msg import Heartbeat
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

HEARTBEAT_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


class OperatorHeartbeatNode(Node):
    """Node 'operator_heartbeat' (see module docstring)."""

    def __init__(self, **node_kwargs) -> None:
        """
        Declare the parameters and start publishing.

        Parameters
        ----------
        **node_kwargs
            Passed to rclpy Node (context, parameter_overrides, namespace).

        Raises
        ------
        ValueError
            If the topic name is empty or the rate is not a positive number.

        """
        super().__init__('operator_heartbeat', **node_kwargs)
        descriptor = ParameterDescriptor(dynamic_typing=True)
        topic = self.declare_parameter('centaurus.operator_heartbeat_topic', None,
                                       descriptor).value
        rate = self.declare_parameter('task.heartbeat_rate_hz', None, descriptor).value
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError('centaurus.operator_heartbeat_topic is missing or empty')
        if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not rate > 0.0:
            raise ValueError(f'task.heartbeat_rate_hz = {rate!r} must be a positive number')
        self._seq = 0
        self._publisher = self.create_publisher(Heartbeat, topic, HEARTBEAT_QOS)
        self._timer = self.create_timer(1.0 / float(rate), self._publish)

    def _publish(self) -> None:
        """Publish Heartbeat(seq + 1)."""
        self._seq = (self._seq + 1) % 2**32
        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.seq = self._seq
        self._publisher.publish(msg)

    def pause(self) -> None:
        """Stop publishing (simulates a lost operator link in tests and lab drills)."""
        self._timer.cancel()

    def resume(self) -> None:
        """Publish again after pause()."""
        self._timer.reset()


def main(args: list[str] | None = None) -> None:
    """
    Start operator_heartbeat (console script 'operator_heartbeat').

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    try:
        node = OperatorHeartbeatNode()
    except ValueError as error:
        rclpy.logging.get_logger('operator_heartbeat').fatal(str(error))
        rclpy.try_shutdown()
        raise SystemExit(1)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
