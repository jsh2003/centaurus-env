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
In-process ROS 2 test harness shared by all L2 node tests (SD5.6, VR-1).

Owner role: verification (Rico) with support from all module owners.

What it does:
    Creates an isolated rclpy context, spins a MultiThreadedExecutor in a background thread and
    offers helpers to wait for conditions and futures. Node tests of arm_interface, base_interface
    and task_server use it together with the L2 doubles in this package, so a node under test and
    its fakes run in ONE process without launch files.

Called by:
    centaurus_arm/test/test_arm_interface_node.py, centaurus_base/test/test_base_interface_node.py,
    centaurus_coordinator/test/test_task_server_node.py, centaurus_tests/test/test_doubles.py.
Calls:
    rclpy only.

Units: all timeouts in seconds (wall clock, time.monotonic()).

Deliberately NOT done here:
    No robot or simulator access, no launch files, no domain-ID management. Test isolation comes
    from unique topic prefixes (unique_prefix()) and localhost-only discovery.
"""

import os
import threading
import time
from typing import Any, Callable
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter


def unique_prefix() -> str:
    """
    Return a topic/action name prefix that is unique for this test run.

    Returns
    -------
        A string like '/test_12345_ab12cd' (no trailing slash). Prepend it to every name in a test
        so parallel test runs or other users on ROS_DOMAIN_ID 0 cannot interfere.

    """
    return f'/test_{os.getpid()}_{uuid.uuid4().hex[:6]}'


def flatten_parameters(params: dict[str, Any], prefix: str = '') -> list[Parameter]:
    """
    Convert a nested dict (YAML-like) into a flat list of rclpy Parameters.

    Parameters
    ----------
    params
        Nested mapping, e.g. {'base': {'max_linear_speed_mps': 0.1}}.
    prefix
        Dotted prefix used for recursion; leave empty.

    Returns
    -------
        Parameters named with dots, e.g. 'base.max_linear_speed_mps', ready for
        Node(parameter_overrides=...).

    """
    flat: list[Parameter] = []
    for key, value in params.items():
        name = f'{prefix}.{key}' if prefix else key
        if isinstance(value, dict):
            flat.extend(flatten_parameters(value, name))
        else:
            flat.append(Parameter(name, value=value))
    return flat


def declare(node: Node, name: str, explicit: Any, default: Any) -> Any:
    """
    Declare a ROS parameter and return its effective value.

    Explicit constructor arguments win over the default; command-line or parameter-file values win
    over both, so a double can be configured from Python tests and from `ros2 run`.

    Parameters
    ----------
    node
        Node that owns the parameter.
    name
        Parameter name.
    explicit
        Value passed by the caller, or None to use the default.
    default
        Default value (also fixes the parameter type).

    Returns
    -------
        The parameter value after overrides.

    """
    value = default if explicit is None else explicit
    return node.declare_parameter(name, value).value


class RosHarness:
    """
    Own an rclpy context plus a background executor for one test.

    Use as a context manager::

        with RosHarness() as ros:
            fake = ros.add(FakeOdometry(..., context=ros.context))
            assert ros.wait_for(lambda: fake.received_count > 0, timeout_s=2.0)
    """

    def __init__(self, num_threads: int = 4) -> None:
        """
        Create the context and start spinning.

        Parameters
        ----------
        num_threads
            Executor threads; >= 2 so blocking action callbacks do not starve timers.

        """
        os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.executor = MultiThreadedExecutor(num_threads=num_threads, context=self.context)
        self._nodes: list[Node] = []
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        """Spin the executor until shutdown (background thread)."""
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def add(self, node: Node) -> Node:
        """
        Add a node (created with context=self.context) to the executor and return it.

        Parameters
        ----------
        node
            Node created with context=self.context.

        Returns
        -------
        Node
            The same node, for chaining.

        """
        self.executor.add_node(node)
        self._nodes.append(node)
        return node

    def make_node(self, name: str) -> Node:
        """
        Create, register and return a plain helper node (e.g. for test clients).

        Parameters
        ----------
        name
            Node name.

        Returns
        -------
        Node
            The created and registered node.

        """
        return self.add(Node(name, context=self.context))

    @staticmethod
    def wait_for(predicate: Callable[[], bool], timeout_s: float = 5.0,
                 period_s: float = 0.01) -> bool:
        """
        Poll predicate until it is true or the timeout expires.

        Parameters
        ----------
        predicate
            Condition to wait for; must be cheap and thread-safe.
        timeout_s
            Maximum waiting time [s].
        period_s
            Poll period [s].

        Returns
        -------
            True if the predicate became true in time, else False.

        """
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(period_s)
        return bool(predicate())

    def wait_future(self, future: Any, timeout_s: float = 5.0) -> Any:
        """
        Wait for an rclpy future and return its result.

        Parameters
        ----------
        future
            rclpy Future (e.g. from send_goal_async or call_async).
        timeout_s
            Maximum waiting time [s].

        Returns
        -------
            future.result().

        Raises
        ------
        TimeoutError
            If the future is not done in time.

        """
        if not self.wait_for(future.done, timeout_s):
            raise TimeoutError(f'future not done after {timeout_s} s')
        return future.result()

    def shutdown(self) -> None:
        """Stop the executor, destroy all nodes and shut the context down."""
        self.executor.shutdown(timeout_sec=2.0)
        for node in self._nodes:
            node.destroy_node()
        if self.context.ok():
            rclpy.shutdown(context=self.context)
        self._thread.join(timeout=2.0)

    def __enter__(self) -> 'RosHarness':
        """Return self for use in a with-statement."""
        return self

    def __exit__(self, *exc: object) -> None:
        """
        Shut down when leaving the with-statement.

        Parameters
        ----------
        *exc
            Exception type, value and traceback of the with-block (ignored).

        """
        self.shutdown()
