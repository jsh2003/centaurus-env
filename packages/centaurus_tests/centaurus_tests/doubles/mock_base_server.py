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
L2 test double: mock base_interface for coordinator tests (SD5.5 tests, FR-4, FR-7, FR-8).

Replaces:
    centaurus_base/base_interface. Serves the MoveBase action (/centaurus/base/move_base) and
    publishes BaseStatus (/centaurus/base/status) with header.frame_id = its odometry frame
    (parameter frame_id, default 'odom'). Names are parameters.
Can simulate:
    Drive duration, success/failure, an imperfect stop (stop_offset added to the goal, so FR-7
    "arm goal from where the base actually stopped" can be tested), hanging forever (move_delay_s
    very large) for time-limit tests. Like base_interface it refuses a goal whose frame_id is
    not its odometry frame (ADR-007), so a coordinator that sends task-frame goals fails.
Records:
    move_goals, cancel_requests, cancel_times (time.monotonic()), heartbeats received.

Called by:
    centaurus_coordinator/test/test_task_server_node.py; standalone via `ros2 run centaurus_tests
    mock_base_server`.
Calls:
    Nothing outside this process.

Node interfaces:
    Action server  <move_base_action>   centaurus_interfaces/action/MoveBase, default QoS
    Publisher      <base_status_topic>  centaurus_interfaces/msg/BaseStatus, reliable depth 10, 10
    Hz
    Subscription   <heartbeat_topic>    centaurus_interfaces/msg/Heartbeat, best effort depth 1
    Service        <base_reset_service> std_srvs/srv/Trigger: clears watchdog_tripped (scripted)

Deliberately NOT done here:
    No control law, no watchdog, no SR-6 interlock (those are tested in centaurus_base).

Owner role: verification (Rico).
Units and frames: m, rad, s; goals, stop poses and BaseStatus in the odometry frame (frame_id).
"""

import math
import threading
import time

from centaurus_interfaces.action import MoveBase
from centaurus_interfaces.msg import BaseStatus, Heartbeat
from centaurus_tests.doubles.harness import declare
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger


class MockBaseServer(Node):
    """Scripted stand-in for base_interface."""

    def __init__(self, *, move_base_action: str | None = None,
                 base_status_topic: str | None = None, heartbeat_topic: str | None = None,
                 move_delay_s: float | None = None, move_succeed: bool | None = None,
                 stop_offset: tuple[float, float, float] = (0.0, 0.0, 0.0),
                 frame_id: str | None = None, base_reset_service: str | None = None,
                 **node_kwargs) -> None:
        """
        Create the mock.

        Parameters
        ----------
        move_base_action
            MoveBase action name.
        base_status_topic
            BaseStatus topic name.
        heartbeat_topic
            Heartbeat topic name (recorded only).
        move_delay_s
            Wall-clock duration [s] of every drive.
        move_succeed
            Scripted outcome of every drive.
        stop_offset
            (dx [m], dy [m], dyaw [rad]) added to the goal to form the reported stop pose.
        frame_id
            Odometry frame name: BaseStatus.header.frame_id and the only accepted goal frame.
        base_reset_service
            Trigger service that clears watchdog_tripped (scripted like base_interface: refused
            with watchdog_reset_refusal when that is set).
        **node_kwargs
            Passed to rclpy Node (e.g. context=...).

        """
        super().__init__('mock_base_server', **node_kwargs)
        self.move_base_action = declare(self, 'move_base_action', move_base_action,
                                        '/centaurus/base/move_base')
        self.base_status_topic = declare(self, 'base_status_topic', base_status_topic,
                                         '/centaurus/base/status')
        self.heartbeat_topic = declare(self, 'heartbeat_topic', heartbeat_topic,
                                       '/centaurus/heartbeat')
        self.move_delay_s = float(declare(self, 'move_delay_s', move_delay_s, 0.2))
        self.move_succeed = bool(declare(self, 'move_succeed', move_succeed, True))
        self.stop_offset = tuple(float(v) for v in stop_offset)
        self.frame_id = declare(self, 'frame_id', frame_id, 'odom')
        self.base_reset_service = declare(self, 'base_reset_service', base_reset_service,
                                          '/centaurus/base/reset')
        self._lock = threading.Lock()
        self.pose = (0.0, 0.0, 0.0)
        self.moving = False
        self.move_goals: list[MoveBase.Goal] = []
        self.cancel_requests = 0
        self.cancel_times: list[float] = []
        self.heartbeats: list[int] = []
        self.watchdog_tripped = False  # reported in BaseStatus; cleared by the reset service
        self.watchdog_reset_refusal = ''  # non-empty: the reset service refuses with this text
        self.watchdog_resets = 0
        group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self, MoveBase, self.move_base_action, execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT, cancel_callback=self._on_cancel,
            callback_group=group)
        self._status_pub = self.create_publisher(BaseStatus, self.base_status_topic, 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Heartbeat, self.heartbeat_topic,
                                 lambda msg: self.heartbeats.append(msg.seq), qos,
                                 callback_group=group)
        self.create_service(Trigger, self.base_reset_service, self._on_reset,
                            callback_group=group)
        self.create_timer(0.1, self.publish_status, callback_group=group)

    def _on_reset(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """
        Count the call; clear watchdog_tripped unless watchdog_reset_refusal is set.

        Parameters
        ----------
        _request
            Incoming service request (empty).
        response
            Response object to fill and return.

        Returns
        -------
        Trigger.Response
            success True ('base watchdog cleared') or False with watchdog_reset_refusal.

        """
        with self._lock:
            self.watchdog_resets += 1
            if self.watchdog_reset_refusal:
                response.success, response.message = False, self.watchdog_reset_refusal
            else:
                self.watchdog_tripped = False
                response.success, response.message = True, 'base watchdog cleared'
        return response

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        """
        Accept and record every cancel request.

        Parameters
        ----------
        _goal_handle
            rclpy ServerGoalHandle of the goal (unused).

        Returns
        -------
        CancelResponse
            CancelResponse.ACCEPT.

        """
        self.cancel_requests += 1
        self.cancel_times.append(time.monotonic())
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle) -> MoveBase.Result:
        """
        Run one scripted drive with feedback; report goal + stop_offset as stop pose.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the goal.

        Returns
        -------
        MoveBase.Result
            The action result (scripted outcome).

        """
        goal = goal_handle.request
        self.move_goals.append(goal)
        result = MoveBase.Result()
        if goal.frame_id != self.frame_id:
            with self._lock:
                result.final_x, result.final_y, result.final_yaw = self.pose
            goal_handle.abort()
            result.reason = (f"goal frame '{goal.frame_id}' is not the base pose frame "
                             f"'{self.frame_id}'")
            return result
        with self._lock:
            self.moving = True
        start = time.monotonic()
        try:
            while time.monotonic() - start < self.move_delay_s:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.reason = 'cancelled'
                    return result
                feedback = MoveBase.Feedback()
                feedback.remaining_distance_m = 1.0 - (time.monotonic() - start) / max(
                    self.move_delay_s, 1e-6)
                goal_handle.publish_feedback(feedback)
                time.sleep(0.01)
            dx, dy, dyaw = self.stop_offset
            with self._lock:
                self.pose = (goal.x + dx, goal.y + dy, goal.yaw + dyaw)
            result.final_x, result.final_y, result.final_yaw = self.pose
            result.error_m = math.hypot(dx, dy)
            result.error_deg = abs(math.degrees(dyaw))
            if not self.move_succeed:
                goal_handle.abort()
                result.reason = 'scripted failure (mock_base_server)'
                return result
            goal_handle.succeed()
            result.success = True
            return result
        finally:
            with self._lock:
                self.moving = False

    def publish_status(self) -> None:
        """Publish BaseStatus with the current pose and flags."""
        msg = BaseStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        with self._lock:
            msg.moving = self.moving
            msg.watchdog_tripped = self.watchdog_tripped
            msg.x, msg.y, msg.yaw = self.pose
        self._status_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    """
    Run the mock standalone (parameters via --ros-args).

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = MockBaseServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
