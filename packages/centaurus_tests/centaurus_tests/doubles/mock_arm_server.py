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
L2 test double: mock arm_interface for coordinator tests (SD5.5 tests, FR-5, FR-7, SR-6).

Replaces:
    centaurus_arm/arm_interface. Serves the same three interfaces with the same types:
    MoveArm action (/centaurus/arm/move_arm), ComputeArmGoal service
    (/centaurus/arm/compute_arm_goal) and the ArmStatus topic (/centaurus/arm/status). Names are
    parameters.
Can simulate:
    Move delay, move success/failure, IK success with scripted joints or IK refusal with a reason,
    in_transport_posture flag (set automatically after a successful 'transport' move, or by hand).
Records:
    move_goals, ik_requests, cancel_requests, cancel_times (time.monotonic()).

Called by:
    centaurus_coordinator/test/test_task_server_node.py, centaurus_tests scenarios in mock mode;
    standalone via `ros2 run centaurus_tests mock_arm_server`.
Calls:
    Nothing outside this process.

Node interfaces:
    Action server   <move_arm_action>          centaurus_interfaces/action/MoveArm, default QoS
    Service server  <compute_arm_goal_service> centaurus_interfaces/srv/ComputeArmGoal
    Publisher       <arm_status_topic>         centaurus_interfaces/msg/ArmStatus, reliable depth
    10,
                                               10 Hz

Deliberately NOT done here:
    No limit checks (the mock accepts 1 s moves; limit tests belong to centaurus_arm), no
    kinematics.

Owner role: verification (Rico).
Units and frames: joint angles [rad], durations [s] (wall clock).
"""

import threading
import time

from centaurus_interfaces.action import MoveArm
from centaurus_interfaces.msg import ArmStatus
from centaurus_interfaces.srv import ComputeArmGoal
from centaurus_tests.doubles.harness import declare
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node


class MockArmServer(Node):
    """Scripted stand-in for arm_interface."""

    def __init__(self, *, move_arm_action: str | None = None,
                 compute_arm_goal_service: str | None = None,
                 arm_status_topic: str | None = None, move_delay_s: float | None = None,
                 move_succeed: bool | None = None, ik_joints: list[float] | None = None,
                 ik_reason: str | None = None, in_transport_posture: bool | None = None,
                 end_effector_pose: PoseStamped | None = None, **node_kwargs) -> None:
        """
        Create the mock.

        Parameters
        ----------
        move_arm_action
            MoveArm action name.
        compute_arm_goal_service
            ComputeArmGoal service name.
        arm_status_topic
            ArmStatus topic name.
        move_delay_s
            Wall-clock duration [s] of every move.
        move_succeed
            Scripted outcome of every move.
        ik_joints
            Joint solution [rad] returned by ComputeArmGoal; empty list -> refuse.
        ik_reason
            Reason returned when the IK is refused.
        in_transport_posture
            Initial value of the transport flag.
        end_effector_pose
            Pose put into every successful MoveArm result (frame = arm base frame); None leaves
            it empty (= no pose reported).
        **node_kwargs
            Passed to rclpy Node (e.g. context=...).

        """
        super().__init__('mock_arm_server', **node_kwargs)
        self.move_arm_action = declare(self, 'move_arm_action', move_arm_action,
                                       '/centaurus/arm/move_arm')
        self.compute_arm_goal_service = declare(self, 'compute_arm_goal_service',
                                                compute_arm_goal_service,
                                                '/centaurus/arm/compute_arm_goal')
        self.arm_status_topic = declare(self, 'arm_status_topic', arm_status_topic,
                                        '/centaurus/arm/status')
        self.move_delay_s = float(declare(self, 'move_delay_s', move_delay_s, 0.2))
        self.move_succeed = bool(declare(self, 'move_succeed', move_succeed, True))
        joints = [0.1] * 7 if ik_joints is None else ik_joints
        self.ik_joints = [float(j) for j in joints]
        self.ik_reason = declare(self, 'ik_reason', ik_reason, 'scripted IK refusal')
        self.end_effector_pose = end_effector_pose
        self._lock = threading.Lock()
        self.in_transport_posture = bool(
            False if in_transport_posture is None else in_transport_posture)
        self.moving = False
        self.move_goals: list[MoveArm.Goal] = []
        self.ik_requests: list[ComputeArmGoal.Request] = []
        self.cancel_requests = 0
        self.cancel_times: list[float] = []
        group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self, MoveArm, self.move_arm_action, execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT, cancel_callback=self._on_cancel,
            callback_group=group)
        self.create_service(ComputeArmGoal, self.compute_arm_goal_service, self._on_ik,
                            callback_group=group)
        self._status_pub = self.create_publisher(ArmStatus, self.arm_status_topic, 10)
        self.create_timer(0.1, self.publish_status, callback_group=group)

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

    def _execute(self, goal_handle) -> MoveArm.Result:
        """
        Run one scripted move with progress feedback.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the goal.

        Returns
        -------
        MoveArm.Result
            The action result (scripted outcome).

        """
        goal = goal_handle.request
        self.move_goals.append(goal)
        with self._lock:
            self.moving = True
            self.in_transport_posture = False
        result = MoveArm.Result()
        start = time.monotonic()
        try:
            while time.monotonic() - start < self.move_delay_s:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.reason = 'cancelled'
                    return result
                feedback = MoveArm.Feedback()
                feedback.progress = min(1.0, (time.monotonic() - start) / self.move_delay_s)
                goal_handle.publish_feedback(feedback)
                time.sleep(0.01)
            if not self.move_succeed:
                goal_handle.abort()
                result.reason = 'scripted failure (mock_arm_server)'
                return result
            with self._lock:
                self.in_transport_posture = goal.named_pose == 'transport'
            goal_handle.succeed()
            result.success = True
            if self.end_effector_pose is not None:
                result.end_effector_pose = self.end_effector_pose
            return result
        finally:
            with self._lock:
                self.moving = False

    def _on_ik(self, request: ComputeArmGoal.Request,
               response: ComputeArmGoal.Response) -> ComputeArmGoal.Response:
        """
        Return the scripted IK solution or refusal.

        Parameters
        ----------
        request
            Incoming service request.
        response
            Response object to fill and return.

        Returns
        -------
        ComputeArmGoal.Response
            The filled ComputeArmGoal response.

        """
        self.ik_requests.append(request)
        if self.ik_joints:
            response.success = True
            response.joint_positions = list(self.ik_joints)
        else:
            response.success = False
            response.reason = self.ik_reason
        return response

    def set_in_transport_posture(self, value: bool) -> None:
        """
        Force the transport flag (e.g. to test the SR-6 interlock).

        Parameters
        ----------
        value
            New value of the in_transport_posture flag.

        """
        with self._lock:
            self.in_transport_posture = value

    def publish_status(self) -> None:
        """Publish ArmStatus with the current flags."""
        msg = ArmStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            msg.in_transport_posture = self.in_transport_posture
            msg.moving = self.moving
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
    node = MockArmServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
