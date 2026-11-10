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
L2 test double: fake platform e-stop input (SD5.3 / SD5.5 tests, SR-5).

Replaces:
    The Ridgeback e-stop state topic (real /r100_0135/platform/emergency_stop, std_msgs/msg/Bool,
    must be read with best-effort QoS according to the R100-0135 interface document).
Can simulate:
    Pressing and releasing the e-stop (press / release).

Called by:
    centaurus_base/test/test_base_interface_node.py; standalone via `ros2 run centaurus_tests
    fake_estop`.
Calls:
    Nothing outside this process.

Node interfaces (name is a parameter):
    Publisher  <topic>  std_msgs/msg/Bool, QoS BEST_EFFORT depth 1, rate_hz

Deliberately NOT done here:
    No latching, no hardware semantics beyond true = stop active.

Owner role: verification (Rico).
Units and frames: none (Bool state); publication rate [Hz].
"""

import threading

from centaurus_tests.doubles.harness import declare
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class FakeEstop(Node):
    """Publish a Bool e-stop state periodically with best-effort QoS."""

    def __init__(self, *, topic: str | None = None, rate_hz: float | None = None,
                 **node_kwargs) -> None:
        """
        Create the publisher.

        Parameters
        ----------
        topic
            E-stop topic name.
        rate_hz
            Publication rate [Hz].
        **node_kwargs
            Passed to rclpy Node (e.g. context=...).

        """
        super().__init__('fake_estop', **node_kwargs)
        self.topic = declare(self, 'topic', topic, '/fake/emergency_stop')
        self.rate_hz = float(declare(self, 'rate_hz', rate_hz, 10.0))
        self._lock = threading.Lock()
        self.active = False
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Bool, self.topic, qos)
        self.create_timer(1.0 / self.rate_hz, self._publish)

    def press(self) -> None:
        """Set the e-stop to active (true) and publish immediately."""
        with self._lock:
            self.active = True
        self._publish()

    def release(self) -> None:
        """Set the e-stop to inactive (false) and publish immediately."""
        with self._lock:
            self.active = False
        self._publish()

    def _publish(self) -> None:
        """Publish the current state."""
        with self._lock:
            self._pub.publish(Bool(data=self.active))


def main(args: list[str] | None = None) -> None:
    """
    Run the fake e-stop standalone (parameters via --ros-args).

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = FakeEstop()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
