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
L2 test double: fake base driver + odometry (SD5.3 tests, FR-4, FR-8, SR-5).

Replaces:
    The Ridgeback platform: the CENTAURUS twist_mux input (sim /r100_0000/centaurus/cmd_vel,
    real /r100_0135/centaurus/cmd_vel, ADR-006; geometry_msgs/msg/TwistStamped) and the odometry
    output (platform/odom/filtered, nav_msgs/msg/Odometry).
Can simulate:
    Ideal kinematic motion (integrates the body-frame command), a stale odometry stream (go_stale /
    resume), teleporting the robot (set_pose).
Records:
    Every received command with its arrival time (twist_log), so tests can assert e.g. "zero
    velocity within 1 s after cancel".

Called by:
    centaurus_base/test/test_base_interface_node.py; standalone via `ros2 run centaurus_tests
    fake_odometry`.
Calls:
    Nothing outside this process.

Node interfaces (all names are parameters):
    Subscription  <cmd_vel_topic>  geometry_msgs/msg/TwistStamped, QoS reliable depth 10
    Publisher     <odom_topic>     nav_msgs/msg/Odometry, QoS reliable depth 10, rate_hz

Units: m, rad, s; pose in the fake 'odom' frame, velocities in the body frame (x forward, y left).

Deliberately NOT done here:
    No slip, no noise, no acceleration limits, no command timeout. The sim-to-real gap is measured
    in centaurus_tests/sysid, not modelled here.

Owner role: verification (Rico).
"""

import math
import threading
import time

from centaurus_tests.doubles.harness import declare
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class FakeOdometry(Node):
    """Integrate received TwistStamped commands and publish Odometry."""

    def __init__(self, *, cmd_vel_topic: str | None = None, odom_topic: str | None = None,
                 rate_hz: float | None = None, frame_id: str | None = None,
                 child_frame_id: str | None = None, **node_kwargs) -> None:
        """
        Create the fake platform.

        Parameters
        ----------
        cmd_vel_topic
            Velocity command topic to subscribe.
        odom_topic
            Odometry topic to publish.
        rate_hz
            Integration and publication rate [Hz].
        frame_id
            Odometry frame name written into the messages.
        child_frame_id
            Base frame name written into the messages.
        **node_kwargs
            Passed to rclpy Node (e.g. context=...).

        """
        super().__init__('fake_odometry', **node_kwargs)
        self.cmd_vel_topic = declare(self, 'cmd_vel_topic', cmd_vel_topic, '/fake/cmd_vel')
        self.odom_topic = declare(self, 'odom_topic', odom_topic, '/fake/odom')
        self.rate_hz = float(declare(self, 'rate_hz', rate_hz, 50.0))
        self.frame_id = declare(self, 'frame_id', frame_id, 'odom')
        self.child_frame_id = declare(self, 'child_frame_id', child_frame_id, 'base_link')
        self._lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self._cmd = (0.0, 0.0, 0.0)
        self.stale = False
        self.twist_log: list[tuple[float, float, float, float]] = []
        self.create_subscription(TwistStamped, self.cmd_vel_topic, self._on_cmd, 10)
        self._pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self._last_step = time.monotonic()
        self.create_timer(1.0 / self.rate_hz, self._step)

    @property
    def received_count(self) -> int:
        """
        Return the number of velocity commands received so far.

        Returns
        -------
        int
            Number of velocity commands received so far.

        """
        return len(self.twist_log)

    def _on_cmd(self, msg: TwistStamped) -> None:
        """
        Store the newest command and log it with its arrival time.

        Parameters
        ----------
        msg
            Received message.

        """
        cmd = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
        with self._lock:
            self._cmd = cmd
            self.twist_log.append((time.monotonic(), *cmd))

    def _step(self) -> None:
        """Integrate the body-frame command and publish odometry unless stale."""
        now = time.monotonic()
        # Stamp and publish while holding the lock, so go_stale() is a barrier: once it has
        # returned, no new message is stamped or handed to the middleware. Only the delivery of
        # messages published before it may still be pending.
        with self._lock:
            dt = now - self._last_step
            self._last_step = now
            vx, vy, wz = self._cmd
            cos_y, sin_y = math.cos(self.yaw), math.sin(self.yaw)
            self.x += (vx * cos_y - vy * sin_y) * dt
            self.y += (vx * sin_y + vy * cos_y) * dt
            self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
            if self.stale:
                return
            msg = Odometry()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.child_frame_id = self.child_frame_id
            msg.pose.pose.position.x = self.x
            msg.pose.pose.position.y = self.y
            msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
            msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
            msg.twist.twist.linear.x = vx
            msg.twist.twist.linear.y = vy
            msg.twist.twist.angular.z = wz
            self._pub.publish(msg)

    def go_stale(self) -> None:
        """Stop publishing odometry (dead EKF / lost driver); nothing is published after return."""
        with self._lock:
            self.stale = True

    def resume(self) -> None:
        """Publish odometry again after go_stale()."""
        with self._lock:
            self.stale = False

    def set_pose(self, x: float, y: float, yaw: float) -> None:
        """
        Teleport the fake robot to x [m], y [m], yaw [rad].

        Parameters
        ----------
        x
            New x position [m] in the fake odometry frame.
        y
            New y position [m] in the fake odometry frame.
        yaw
            New heading [rad].

        """
        with self._lock:
            self.x, self.y, self.yaw = x, y, yaw

    def first_zero_command_after(self, t_s: float) -> float | None:
        """
        Return the arrival time of the first all-zero command at or after t_s, or None.

        Parameters
        ----------
        t_s
            time.monotonic() timestamp [s], e.g. when the cancel was sent.

        Returns
        -------
        float | None
            Arrival time [s] of the first all-zero command, or None.

        """
        with self._lock:
            log = list(self.twist_log)
        for stamp, vx, vy, wz in log:
            if stamp >= t_s and vx == 0.0 and vy == 0.0 and wz == 0.0:
                return stamp
        return None

    def last_command(self) -> tuple[float, float, float]:
        """
        Return the newest (vx [m/s], vy [m/s], wz [rad/s]) command.

        Returns
        -------
        tuple[float, float, float]
            (vx [m/s], vy [m/s], wz [rad/s]) of the newest command.

        """
        with self._lock:
            return self._cmd


def main(args: list[str] | None = None) -> None:
    """
    Run the fake platform standalone (parameters via --ros-args).

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = FakeOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
