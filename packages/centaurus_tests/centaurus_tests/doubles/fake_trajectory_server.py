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
L2 test double: fake arm joint trajectory controller (SD5.2 tests, FR-5, SR-3).

Replaces:
    The real arm controller action server — in sim
    /r100_0000/arm_0_joint_trajectory_controller/follow_joint_trajectory, on hardware the Kortex
    driver (name TODO VERIFY). Type control_msgs/action/FollowJointTrajectory.
Can simulate:
    A JointState topic shared with other joints (extra_joints, like the sim's arm + wheel topic).
    Execution delay (delay_s), success or failure (succeed), cancellation, and optionally publishes
    sensor_msgs/JointState with the last reached positions so transport-posture checks work.
Records:
    Every received goal (goals), number of cancel requests (cancel_requests).

Called by:
    centaurus_arm/test/test_arm_interface_node.py; standalone via `ros2 run centaurus_tests
    fake_trajectory_server`.
Calls:
    Nothing outside this process.

Node interfaces (all names are parameters):
    Action server  <action_name>         control_msgs/action/FollowJointTrajectory, default QoS
    Publisher      <joint_states_topic>  sensor_msgs/msg/JointState, QoS reliable depth 10, 20 Hz
                                         (only if joint_states_topic is non-empty)

Deliberately NOT done here:
    No interpolation, no tolerance checking, no physics. Reached positions jump to the last point.

Owner role: verification (Rico).
Units and frames: joint angles [rad], delay [s] (wall clock).
"""

import threading
import time

from centaurus_tests.doubles.harness import declare
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState


class FakeTrajectoryServer(Node):
    """FollowJointTrajectory server with scripted delay and outcome."""

    def __init__(self, *, action_name: str | None = None,
                 joint_names: list[str] | None = None,
                 joint_states_topic: str | None = None,
                 delay_s: float | None = None, succeed: bool | None = None,
                 initial_positions: list[float] | None = None,
                 extra_joints: list[str] | None = None, **node_kwargs) -> None:
        """
        Create the server.

        Parameters
        ----------
        action_name
            Absolute action name to serve.
        joint_names
            Joint names published in JointState (7 for the Gen3).
        joint_states_topic
            JointState topic; empty string disables publishing.
        delay_s
            Time [s] before the goal finishes (wall clock).
        succeed
            True -> succeed with error_code SUCCESSFUL; False -> abort with
            PATH_TOLERANCE_VIOLATED.
        initial_positions
            Initial joint positions [rad].
        extra_joints
            Additional joint names published first in the same JointState with position 0.0, to
            mimic the shared arm + wheel topic of the sim (/r100_0000/platform/joint_states,
            verified 12 Nov). Names are caller-chosen test values.
        **node_kwargs
            Passed to rclpy Node (e.g. context=...).

        """
        super().__init__('fake_trajectory_server', **node_kwargs)
        default_joints = [f'arm_0_joint_{i}' for i in range(1, 8)]
        self.action_name = declare(self, 'action_name', action_name,
                                   '/fake/follow_joint_trajectory')
        self.joint_names = list(declare(self, 'joint_names', joint_names, default_joints))
        self.joint_states_topic = declare(self, 'joint_states_topic', joint_states_topic, '')
        self.delay_s = float(declare(self, 'delay_s', delay_s, 0.0))
        self.succeed = bool(declare(self, 'succeed', succeed, True))
        self.extra_joints = list(extra_joints or [])
        start = initial_positions or [0.0] * len(self.joint_names)
        self._lock = threading.Lock()
        self.positions = [float(p) for p in start]
        self.goals: list[FollowJointTrajectory.Goal] = []
        self.freeze = False  # True: report success but leave the joints where they are (F1)
        self.cancel_requests = 0
        group = ReentrantCallbackGroup()
        self._server = ActionServer(
            self, FollowJointTrajectory, self.action_name,
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=self._on_cancel,
            callback_group=group)
        self._joint_pub = None
        if self.joint_states_topic:
            self._joint_pub = self.create_publisher(JointState, self.joint_states_topic, 10)
            self.create_timer(0.05, self._publish_joint_state, callback_group=group)

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        """
        Accept every cancel request and count it.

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
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle) -> FollowJointTrajectory.Result:
        """
        Wait delay_s (cancellable), then succeed or abort as scripted.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the goal.

        Returns
        -------
        FollowJointTrajectory.Result
            The action result (scripted outcome).

        """
        request = goal_handle.request
        self.goals.append(request)
        result = FollowJointTrajectory.Result()
        deadline = time.monotonic() + self.delay_s
        while time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_string = 'cancelled'
                return result
            time.sleep(0.005)
        if not self.succeed:
            goal_handle.abort()
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = 'scripted failure (fake_trajectory_server)'
            return result
        points = request.trajectory.points
        if points and not self.freeze:
            with self._lock:
                self.positions = [float(p) for p in points[-1].positions]
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    def _publish_joint_state(self) -> None:
        """Publish the current fake joint positions."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.extra_joints + list(self.joint_names)
        with self._lock:
            msg.position = [0.0] * len(self.extra_joints) + list(self.positions)
        self._joint_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    """
    Run the fake controller standalone (parameters via --ros-args).

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = FakeTrajectoryServer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
