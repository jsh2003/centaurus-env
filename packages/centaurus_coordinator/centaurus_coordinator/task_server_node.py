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
ROS 2 node task_server: the task coordinator (SD5.4, SD5.5, FR-1, FR-3, FR-7, FR-8, SR-4, SR-5).

Owner role: coordinator / sequencer (Hof).

What it does:
    Thin wrapper around centaurus_coordinator.core.task_runner.TaskRunner. Serves ExecuteTask,
    runs the runner on a timer, publishes TaskStatus at task.status_rate_hz (2 Hz, >= 1 Hz in every
    state, FR-8), publishes the Heartbeat for the base watchdog at task.heartbeat_rate_hz (10 Hz,
    SR-5), and offers the operator reset service (SR-4). ExecuteTask cancel -> TaskRunner.cancel(),
    which cancels the MoveArm / MoveBase goals in the same callback (both robots stop within 1 s).
    The node only talks to arm_interface and base_interface — never directly to the robots.

Called by: operator / scenario scripts (ExecuteTask, reset), RViz / logging (TaskStatus).
Calls: arm_interface (MoveArm, ComputeArmGoal, ArmStatus), base_interface (MoveBase, BaseStatus,
    Heartbeat).

Node interfaces (names are parameters from the target YAML; never hard-coded):
    Action server  centaurus.execute_task_action      centaurus_interfaces/action/ExecuteTask
                   (/centaurus/execute_task), default action QoS
    Publisher      centaurus.task_status_topic        centaurus_interfaces/msg/TaskStatus
                   (/centaurus/task_status), QoS reliable, depth 10, task.status_rate_hz
    Service        centaurus.reset_service            std_srvs/srv/Trigger (/centaurus/reset)
    Publisher      centaurus.heartbeat_topic          centaurus_interfaces/msg/Heartbeat
                   (/centaurus/heartbeat), QoS BEST EFFORT, depth 1, task.heartbeat_rate_hz
    Action client  centaurus.move_arm_action          centaurus_interfaces/action/MoveArm
    Service client centaurus.compute_arm_goal_service centaurus_interfaces/srv/ComputeArmGoal
    Subscription   centaurus.arm_status_topic         centaurus_interfaces/msg/ArmStatus,
                   QoS reliable, depth 10
    Action client  centaurus.move_base_action         centaurus_interfaces/action/MoveBase
    Subscription   centaurus.base_status_topic        centaurus_interfaces/msg/BaseStatus,
                   QoS reliable, depth 10

Deliberately NOT done here: no trajectories, no velocities, no IK (motion layers), no Nav2/AMCL.

Units and frames: ExecuteTask targets in the task frame [m] (centaurus.task_frame_id); MoveBase
    goals and results in the odometry frame of base_interface (BaseStatus.header.frame_id,
    converted inside TaskRunner, ADR-007); rates [Hz]; timeouts [s].
"""

from centaurus_coordinator.core.clients import (ArmClient, ArmSnapshot, BaseClient, BaseSnapshot,
                                                StepHandle)
from centaurus_coordinator.core.task_frame import Pose2D
from centaurus_interfaces.action import ExecuteTask
import rclpy
from rclpy.action import CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


class RosArmClient(ArmClient):
    """ArmClient over MoveArm / ComputeArmGoal / ArmStatus."""

    def __init__(self, node: Node, move_arm_action: str, compute_arm_goal_service: str,
                 arm_status_topic: str, arm_base_frame: str) -> None:
        """
        Create the action client, service client and status subscription.

        Parameters
        ----------
        node
            Owning node (task_server).
        move_arm_action
            MoveArm action name.
        compute_arm_goal_service
            ComputeArmGoal service name.
        arm_status_topic
            ArmStatus topic name.
        arm_base_frame
            Frame id written into ComputeArmGoal requests (arm.base_frame).

        """
        # TODO(SD5.5): 1. ActionClient(MoveArm), create_client(ComputeArmGoal), subscription
        #              ArmStatus (reliable, depth 10) storing msg + monotonic receive time
        raise NotImplementedError('SD5.5: RosArmClient.__init__')

    def move_named(self, name: str, duration_s: float) -> StepHandle:
        """
        Send MoveArm(named_pose=name, duration_s) and return a handle wrapping the futures.

        Parameters
        ----------
        name
            Named pose from named_poses.yaml, e.g. 'transport'.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step.

        """
        # TODO(SD5.5): 1. send_goal_async; handle maps goal response + result to StepResult
        raise NotImplementedError('SD5.5: RosArmClient.move_named')

    def move_joints(self, joints: tuple[float, ...], duration_s: float) -> StepHandle:
        """
        Send MoveArm(joint_positions=joints, duration_s) and return a handle.

        Parameters
        ----------
        joints
            7 joint angles [rad], joint order joint_1 .. joint_7.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step.

        """
        # TODO(SD5.5): 1. as move_named with named_pose = ''
        raise NotImplementedError('SD5.5: RosArmClient.move_joints')

    def compute_arm_goal(self, position_m: tuple[float, float, float],
                         tool_axis: tuple[float, float, float]) -> StepHandle:
        """
        Call ComputeArmGoal; the handle's payload is the joint tuple on success.

        Parameters
        ----------
        position_m
            Target end-effector position (x, y, z) [m] in the arm base frame.
        tool_axis
            Desired tool axis, unit vector, arm base frame.

        Returns
        -------
        StepHandle
            Handle of the started IK request; payload = joint tuple on success.

        """
        # TODO(SD5.5): 1. PoseStamped in arm_base_frame, orientation with z axis = tool_axis
        # TODO(SD5.5): 2. call_async; handle maps the response to StepResult
        raise NotImplementedError('SD5.5: RosArmClient.compute_arm_goal')

    def snapshot(self) -> ArmSnapshot:
        """
        Return the latest ArmStatus with its age (inf if none).

        Returns
        -------
        ArmSnapshot
            Latest status snapshot including its age [s].

        """
        # TODO(SD5.5): 1. build ArmSnapshot from the stored message and receive time
        raise NotImplementedError('SD5.5: RosArmClient.snapshot')


class RosBaseClient(BaseClient):
    """BaseClient over MoveBase / BaseStatus."""

    def __init__(self, node: Node, move_base_action: str, base_status_topic: str) -> None:
        """
        Create the action client and the status subscription.

        Parameters
        ----------
        node
            Owning node (task_server).
        move_base_action
            MoveBase action name.
        base_status_topic
            BaseStatus topic name.

        """
        # TODO(SD5.5): 1. ActionClient(MoveBase); subscription BaseStatus (reliable, depth 10)
        raise NotImplementedError('SD5.5: RosBaseClient.__init__')

    def move_to(self, goal: Pose2D, frame_id: str) -> StepHandle:
        """
        Send MoveBase(frame_id, x, y, yaw); payload = Pose2D(final_x, final_y, final_yaw).

        Parameters
        ----------
        goal
            Base goal in the odometry frame [m, rad].
        frame_id
            Frame of the goal; must be BaseStatus.header.frame_id (BaseSnapshot.frame_id).

        Returns
        -------
        StepHandle
            Handle of the started MoveBase step; payload = measured stop Pose2D (odometry
            frame).

        """
        # TODO(SD5.5): 1. send_goal_async; handle maps the result to StepResult (success ->
        #              SUCCEEDED with the payload; else FAILED with result.reason unchanged)
        raise NotImplementedError('SD5.5: RosBaseClient.move_to')

    def snapshot(self) -> BaseSnapshot:
        """
        Return the latest BaseStatus with its age (inf if none).

        Returns
        -------
        BaseSnapshot
            Latest status snapshot including its age [s].

        """
        # TODO(SD5.5): 1. build BaseSnapshot from the stored message and receive time;
        #              frame_id = msg.header.frame_id ('' if no message arrived yet)
        raise NotImplementedError('SD5.5: RosBaseClient.snapshot')


class TaskServerNode(Node):
    """Node 'task_server' (see module docstring for all interfaces and QoS)."""

    def __init__(self, arm_client: ArmClient | None = None,
                 base_client: BaseClient | None = None, **node_kwargs) -> None:
        """
        Declare parameters, validate the config, build the runner and all interfaces.

        Parameters
        ----------
        arm_client
            ArmClient; None = RosArmClient from the parameters.
        base_client
            BaseClient; None = RosBaseClient from the parameters.
        **node_kwargs
            Passed to rclpy Node (context, parameter_overrides, namespace).

        Raises
        ------
        ValueError
            If config_schema.validate_config refuses the parameters (e.g. TODO VERIFY
            names still empty with target real) — the coordinator refuses to start.

        """
        super().__init__('task_server', **node_kwargs)
        self._arm_client = arm_client
        self._base_client = base_client
        # TODO(SD5.5): 1. params = self._load_parameters(); validate_config(params, target) ->
        #              ValueError with all problems
        # TODO(SD5.5): 2. default clients if None; TaskRunner(..., clock=time.monotonic)
        # TODO(SD5.5): 3. self._create_interfaces(); timers: runner tick (20 Hz), status
        #              (status_rate_hz), heartbeat (heartbeat_rate_hz)
        self._params = self._load_parameters()

    def _load_parameters(self) -> dict:
        """
        Declare all centaurus.*, task.*, splitter.*, arm.*, base.* parameters; return them flat.

        Returns
        -------
            Dict dotted key -> value for config_schema.validate_config.

        """
        # TODO(SD5.5): 1. declare with the types of common.yaml; names without defaults
        raise NotImplementedError('SD5.5: TaskServerNode._load_parameters')

    def _create_interfaces(self) -> None:
        """Create the ExecuteTask server, TaskStatus and Heartbeat publishers, reset service."""
        # TODO(SD5.5): 1. ActionServer(ExecuteTask, goal/cancel/execute callbacks, Reentrant)
        # TODO(SD5.5): 2. TaskStatus publisher (reliable, 10); Heartbeat (best effort, depth 1)
        # TODO(SD5.5): 3. create_service(Trigger, reset_service, self._on_reset)
        raise NotImplementedError('SD5.5: TaskServerNode._create_interfaces')

    def _on_execute_goal(self, goal: ExecuteTask.Goal) -> GoalResponse:
        """
        Accept a goal only in IDLE without pending reset; else REJECT (reason logged).

        Parameters
        ----------
        goal
            Incoming ExecuteTask goal.

        Returns
        -------
        GoalResponse
            GoalResponse.ACCEPT in IDLE without pending reset, else REJECT.

        """
        # TODO(SD5.5): 1. check target.header.frame_id == centaurus.task_frame_id (the only use
        #              of this name; MoveBase uses the odometry frame); may_accept_task
        raise NotImplementedError('SD5.5: TaskServerNode._on_execute_goal')

    def _on_execute_cancel(self, goal_handle) -> CancelResponse:
        """
        Cancel immediately: TaskRunner.cancel() in this callback (FR-8).

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the goal.

        Returns
        -------
        CancelResponse
            CancelResponse.ACCEPT.

        """
        # TODO(SD5.5): 1. runner.cancel('operator cancel'); return CancelResponse.ACCEPT
        raise NotImplementedError('SD5.5: TaskServerNode._on_execute_cancel')

    def _execute_task(self, goal_handle) -> ExecuteTask.Result:
        """
        Submit the target and wait (Event) until the runner reports finished.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the ExecuteTask goal.

        Returns
        -------
            ExecuteTask.Result with success, reason and the logged error estimate.

        """
        # TODO(SD5.5): 1. TaskTarget from the PoseStamped (position, tool axis = quaternion z)
        # TODO(SD5.5): 2. runner.submit; Refused -> abort with reason
        # TODO(SD5.5): 3. publish feedback (state, step, remaining distance) from snapshots
        # TODO(SD5.5): 4. finished -> succeed / abort / canceled with the final snapshot
        raise NotImplementedError('SD5.5: TaskServerNode._execute_task')

    def _on_tick(self) -> None:
        """Timer: runner.tick() and remember the snapshot for status and feedback."""
        # TODO(SD5.5): 1. snapshot = runner.tick(); store; set the finished Event if finished
        raise NotImplementedError('SD5.5: TaskServerNode._on_tick')

    def _publish_status(self) -> None:
        """Publish TaskStatus from the latest snapshot (every state, >= 1 Hz)."""
        # TODO(SD5.5): 1. header.stamp = now; state name, step, task_id, message, reset_required
        raise NotImplementedError('SD5.5: TaskServerNode._publish_status')

    def _publish_heartbeat(self) -> None:
        """Publish Heartbeat(seq + 1) for the base watchdog (SR-5)."""
        # TODO(SD5.5): 1. increment seq (wrap at 2**32), stamp, publish
        raise NotImplementedError('SD5.5: TaskServerNode._publish_heartbeat')

    def _on_reset(self, request: Trigger.Request,
                  response: Trigger.Response) -> Trigger.Response:
        """
        Operator reset (SR-4): success only from STOP with both robots standing still.

        Parameters
        ----------
        request
            Incoming service request.
        response
            Response object to fill and return.

        Returns
        -------
        Trigger.Response
            The filled Trigger response (success, message).

        """
        # TODO(SD5.5): 1. result = runner.reset(); response.success = result.ok; message = reason
        raise NotImplementedError('SD5.5: TaskServerNode._on_reset')


def main(args: list[str] | None = None) -> None:
    """
    Start task_server with a MultiThreadedExecutor (console script 'task_server').

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = TaskServerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
