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
                   (/centaurus/task_status), QoS reliable, depth 10, task.status_rate_hz and
                   additionally at once on every state change (short steps are never missed)
    Service        centaurus.reset_service            std_srvs/srv/Trigger (/centaurus/reset):
                   leaves STOP and clears a latched base watchdog (also in IDLE, SR-4)
    Publisher      centaurus.heartbeat_topic          centaurus_interfaces/msg/Heartbeat
                   (/centaurus/heartbeat), QoS BEST EFFORT, depth 1, task.heartbeat_rate_hz
    Subscription   centaurus.operator_heartbeat_topic centaurus_interfaces/msg/Heartbeat from the
                   operator laptop (/centaurus/operator_heartbeat), QoS BEST EFFORT, depth 1;
                   older than task.operator_heartbeat_timeout_s -> STOP (SR-5, ADR-008)
    Action client  centaurus.move_arm_action          centaurus_interfaces/action/MoveArm
    Service client centaurus.compute_arm_goal_service centaurus_interfaces/srv/ComputeArmGoal
    Subscription   centaurus.arm_status_topic         centaurus_interfaces/msg/ArmStatus,
                   QoS reliable, depth 10
    Action client  centaurus.move_base_action         centaurus_interfaces/action/MoveBase
    Subscription   centaurus.base_status_topic        centaurus_interfaces/msg/BaseStatus,
                   QoS reliable, depth 10
    Service client centaurus.base_reset_service       std_srvs/srv/Trigger
                   (/centaurus/base/reset), called by the operator reset only

Threading: callbacks run in a MultiThreadedExecutor with one ReentrantCallbackGroup; every call
    into the (not thread-safe) TaskRunner holds one lock. The ExecuteTask execute callback waits
    for the runner, the runner tick timer keeps running meanwhile.

Deliberately NOT done here: no trajectories, no velocities, no IK (motion layers), no Nav2/AMCL.

Units and frames: ExecuteTask targets in the task frame [m] (centaurus.task_frame_id); MoveBase
    goals and results in the odometry frame of base_interface (BaseStatus.header.frame_id,
    converted inside TaskRunner, ADR-007); rates [Hz]; timeouts [s].
"""

import math
import threading
import time

from centaurus_coordinator.core.clients import (ArmClient, ArmSnapshot, BaseClient, BaseSnapshot,
                                                EndEffectorPose, StepHandle, StepResult,
                                                StepStatus)
from centaurus_coordinator.core.config_schema import TASK_SERVER_TICK_HZ, validate_config
from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.safety_supervisor import SafetySupervisor
from centaurus_coordinator.core.state_machine import State
from centaurus_coordinator.core.target_splitter import (base_only_target, MODE_BASE_ONLY,
                                                        MODE_FULL, SplitterConfig, TaskTarget)
from centaurus_coordinator.core.task_frame import Pose2D
from centaurus_coordinator.core.task_runner import RunnerConfig, TaskRunner
from centaurus_interfaces.action import ExecuteTask, MoveArm, MoveBase
from centaurus_interfaces.msg import ArmStatus, BaseStatus, Heartbeat, TaskStatus
from centaurus_interfaces.srv import ComputeArmGoal
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

TICK_RATE_HZ = TASK_SERVER_TICK_HZ  # runner tick (single source: config_schema); never blocks
FEEDBACK_PERIOD_S = 0.2  # ExecuteTask feedback period while a task runs
SERVER_WAIT_S = 5.0  # a motion-layer server that is not discovered within this -> step FAILED
BASE_RESET_TIMEOUT_S = 2.0  # wait for the base watchdog reset service (operator reset only)
UNIT_QUATERNION_TOLERANCE = 1e-3  # allowed | |q| - 1 | of the ExecuteTask target / MoveArm pose

# Parameters of task_server: (dotted name, kind). Names have no defaults (CLAUDE.md §2): a missing
# or empty name is reported by config_schema.validate_config and the node refuses to start.
NAME_PARAMETERS = (
    'target',
    'centaurus.task_frame_id', 'centaurus.execute_task_action', 'centaurus.task_status_topic',
    'centaurus.reset_service', 'centaurus.move_arm_action', 'centaurus.compute_arm_goal_service',
    'centaurus.arm_status_topic', 'centaurus.move_base_action', 'centaurus.base_status_topic',
    'centaurus.base_reset_service',
    'centaurus.heartbeat_topic', 'centaurus.operator_heartbeat_topic',
    'arm.trajectory_action', 'arm.joint_prefix', 'arm.joint_states_topic', 'arm.base_frame',
    'arm.robot_description_topic',
    'base.cmd_vel_topic', 'base.odom_topic', 'base.estop_topic',
)
FLAG_PARAMETERS = ('arm.joint_prefix_verified',)
NUMBER_PARAMETERS = (
    'arm.min_move_duration_s', 'base.max_linear_speed_mps', 'base.max_angular_speed_radps',
    'arm.joint_state_timeout_s', 'base.arm_status_timeout_s', 'base.control_rate_hz',
    'splitter.standoff_m', 'splitter.arm_base_x_m', 'splitter.arm_base_y_m',
    'splitter.ridgeback_top_height_m', 'splitter.t_mount_m',
    'splitter.reach_m', 'splitter.z_min_m', 'splitter.z_max_m',
    'task.status_rate_hz', 'task.heartbeat_rate_hz', 'task.status_timeout_s',
    'task.arm_transport_duration_s', 'task.arm_reach_duration_s', 'task.arm_step_timeout_s',
    'task.base_step_timeout_s', 'task.operator_heartbeat_timeout_s',
)
LIST_PARAMETERS = ('arm.soft_joint_lower_deg', 'arm.soft_joint_upper_deg')  # checked only
# Numbers the node itself needs (the others are only checked by validate_config).
REQUIRED_NUMBERS = tuple(n for n in NUMBER_PARAMETERS if n.startswith(('splitter.', 'task.')))


class _ActionStep(StepHandle):
    """StepHandle over one action goal; sends lazily once the server is discovered."""

    def __init__(self, client: ActionClient, goal, to_result, what: str) -> None:
        """
        Create the step and send the goal if the server is already available.

        Parameters
        ----------
        client
            rclpy ActionClient of the motion layer.
        goal
            Goal message to send.
        to_result
            Function (action result message) -> StepResult.
        what
            Short name for reasons, e.g. 'MoveArm'.

        """
        self._client = client
        self._goal = goal
        self._to_result = to_result
        self._what = what
        self._lock = threading.Lock()
        self._created_s = time.monotonic()
        self._send_future = None
        self._goal_handle = None
        self._result_future = None
        self._cancelled = False
        self._try_send()

    def _try_send(self) -> None:
        """Send the goal once the action server is discovered (never after a cancel)."""
        with self._lock:
            if self._send_future is not None or self._cancelled:
                return
            if not self._client.server_is_ready():
                return
            self._send_future = self._client.send_goal_async(self._goal)
        self._send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        """
        Store the goal handle; request the result; cancel at once if cancel came first.

        Parameters
        ----------
        future
            Future of send_goal_async.

        """
        goal_handle = future.result()
        with self._lock:
            self._goal_handle = goal_handle
            cancelled = self._cancelled
            if goal_handle is not None and goal_handle.accepted:
                self._result_future = goal_handle.get_result_async()
        if cancelled and goal_handle is not None and goal_handle.accepted:
            goal_handle.cancel_goal_async()

    def poll(self) -> StepResult:
        """
        Return the current StepResult without blocking.

        Returns
        -------
        StepResult
            PENDING, SUCCEEDED (with payload) or FAILED (with the motion layer's reason).

        """
        self._try_send()
        with self._lock:
            cancelled = self._cancelled
            sent = self._send_future is not None
            goal_handle = self._goal_handle
            result_future = self._result_future
        if cancelled:
            return StepResult(StepStatus.FAILED, 'cancelled')
        if not sent:
            if time.monotonic() - self._created_s > SERVER_WAIT_S:
                return StepResult(StepStatus.FAILED,
                                  f'{self._what} server not available after {SERVER_WAIT_S:.0f} s')
            return StepResult(StepStatus.PENDING)
        if goal_handle is None:
            return StepResult(StepStatus.PENDING)
        if not goal_handle.accepted:
            return StepResult(StepStatus.FAILED, f'{self._what} goal rejected')
        if result_future is None or not result_future.done():
            return StepResult(StepStatus.PENDING)
        return self._to_result(result_future.result().result)

    def cancel(self) -> None:
        """Cancel the goal now; a goal still being sent is cancelled as soon as it is accepted."""
        with self._lock:
            self._cancelled = True
            goal_handle = self._goal_handle
        if goal_handle is not None and goal_handle.accepted:
            goal_handle.cancel_goal_async()


class _ServiceStep(StepHandle):
    """StepHandle over one service call; calls lazily once the service is discovered."""

    def __init__(self, client, request, to_result, what: str) -> None:
        """
        Create the step and call the service if it is already available.

        Parameters
        ----------
        client
            rclpy service client.
        request
            Request message.
        to_result
            Function (response message) -> StepResult.
        what
            Short name for reasons, e.g. 'ComputeArmGoal'.

        """
        self._client = client
        self._request = request
        self._to_result = to_result
        self._what = what
        self._lock = threading.Lock()
        self._created_s = time.monotonic()
        self._future = None
        self._cancelled = False
        self._try_call()

    def _try_call(self) -> None:
        """Call the service once it is discovered (never after a cancel)."""
        with self._lock:
            if self._future is None and not self._cancelled and self._client.service_is_ready():
                self._future = self._client.call_async(self._request)

    def poll(self) -> StepResult:
        """
        Return the current StepResult without blocking.

        Returns
        -------
        StepResult
            PENDING, SUCCEEDED (with payload) or FAILED (with the service's reason).

        """
        self._try_call()
        with self._lock:
            cancelled, future = self._cancelled, self._future
        if cancelled:
            return StepResult(StepStatus.FAILED, 'cancelled')
        if future is None:
            if time.monotonic() - self._created_s > SERVER_WAIT_S:
                return StepResult(StepStatus.FAILED,
                                  f'{self._what} service not available after '
                                  f'{SERVER_WAIT_S:.0f} s')
            return StepResult(StepStatus.PENDING)
        if not future.done():
            return StepResult(StepStatus.PENDING)
        return self._to_result(future.result())

    def cancel(self) -> None:
        """Forget the call (a service call cannot be cancelled; the answer is ignored)."""
        with self._lock:
            self._cancelled = True


def _move_arm_result(result: MoveArm.Result, arm_base_frame: str) -> StepResult:
    """
    Map a MoveArm result to a StepResult (success only on the controller's confirmation, FR-5).

    Parameters
    ----------
    result
        MoveArm.Result.
    arm_base_frame
        arm.base_frame; an end_effector_pose in any other frame is ignored (no estimate).

    Returns
    -------
    StepResult
        SUCCEEDED with payload EndEffectorPose (arm base frame) or None, or FAILED with the
        reason of arm_interface.

    """
    if not result.success:
        return StepResult(StepStatus.FAILED, result.reason or 'MoveArm failed without a reason')
    pose = result.end_effector_pose
    if not pose.header.frame_id or pose.header.frame_id != arm_base_frame:
        return StepResult(StepStatus.SUCCEEDED)  # no estimate; success is unaffected
    p, q = pose.pose.position, pose.pose.orientation
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not abs(norm - 1.0) <= UNIT_QUATERNION_TOLERANCE:  # also refuses NaN and (0, 0, 0, 0)
        return StepResult(StepStatus.SUCCEEDED)
    axis = tool_axis_from_quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm)
    return StepResult(StepStatus.SUCCEEDED,
                      payload=EndEffectorPose((p.x, p.y, p.z), axis))


def _move_base_result(result: MoveBase.Result) -> StepResult:
    """
    Map a MoveBase result to a StepResult; payload = measured stop pose (odometry frame).

    Parameters
    ----------
    result
        MoveBase.Result.

    Returns
    -------
    StepResult
        SUCCEEDED with Pose2D(final_x, final_y, final_yaw), or FAILED with the reason unchanged.

    """
    stop = Pose2D(result.final_x, result.final_y, result.final_yaw)
    if result.success:
        return StepResult(StepStatus.SUCCEEDED, payload=stop)
    return StepResult(StepStatus.FAILED, result.reason or 'MoveBase failed without a reason',
                      stop)


def _arm_goal_result(response: ComputeArmGoal.Response) -> StepResult:
    """
    Map a ComputeArmGoal response to a StepResult; payload = the joint tuple.

    Parameters
    ----------
    response
        ComputeArmGoal.Response.

    Returns
    -------
    StepResult
        SUCCEEDED with the joint angles, or FAILED with the IK reason.

    """
    if response.success:
        return StepResult(StepStatus.SUCCEEDED, payload=tuple(response.joint_positions))
    return StepResult(StepStatus.FAILED, response.reason or 'ComputeArmGoal refused')


def tool_axis_from_quaternion(x: float, y: float, z: float,
                              w: float) -> tuple[float, float, float]:
    """
    Return the local +z axis of a unit quaternion (the tool axis convention of ExecuteTask).

    Parameters
    ----------
    x, y, z, w
        Quaternion components.

    Returns
    -------
    tuple[float, float, float]
        Third column of the rotation matrix.

    """
    return (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))


def quaternion_from_tool_axis(axis: tuple[float, float, float]) -> tuple[float, float, float,
                                                                         float]:
    """
    Return a quaternion (x, y, z, w) whose local +z axis is the given unit axis.

    The rotation about the tool axis is free (not specified, CLAUDE.md §6); this picks the
    shortest rotation from +z.

    Parameters
    ----------
    axis
        Tool axis, unit vector.

    Returns
    -------
    tuple[float, float, float, float]
        Unit quaternion (x, y, z, w).

    """
    ax, ay, az = axis
    w = 1.0 + az
    if w < 1e-9:  # axis = -z: 180 deg about x
        return (1.0, 0.0, 0.0, 0.0)
    x, y = -ay, ax
    n = math.sqrt(x * x + y * y + w * w)
    return (x / n, y / n, 0.0, w / n)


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
        group = ReentrantCallbackGroup()
        self._arm_base_frame = arm_base_frame
        self._lock = threading.Lock()
        self._status: ArmStatus | None = None
        self._received_s = 0.0
        self._move = ActionClient(node, MoveArm, move_arm_action, callback_group=group)
        self._ik = node.create_client(ComputeArmGoal, compute_arm_goal_service,
                                      callback_group=group)
        node.create_subscription(ArmStatus, arm_status_topic, self._on_status, 10,
                                 callback_group=group)

    def _on_status(self, msg: ArmStatus) -> None:
        """
        Store the latest ArmStatus with its monotonic receive time.

        Parameters
        ----------
        msg
            Incoming ArmStatus.

        """
        with self._lock:
            self._status, self._received_s = msg, time.monotonic()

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
        goal = MoveArm.Goal()
        goal.named_pose = name
        goal.duration_s = float(duration_s)
        return _ActionStep(self._move, goal,
                           lambda r: _move_arm_result(r, self._arm_base_frame), 'MoveArm')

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
        goal = MoveArm.Goal()
        goal.named_pose = ''
        goal.joint_positions = [float(j) for j in joints]
        goal.duration_s = float(duration_s)
        return _ActionStep(self._move, goal,
                           lambda r: _move_arm_result(r, self._arm_base_frame), 'MoveArm')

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
        request = ComputeArmGoal.Request()
        target = PoseStamped()
        target.header.frame_id = self._arm_base_frame
        target.pose.position.x, target.pose.position.y, target.pose.position.z = (
            float(v) for v in position_m)
        q = quaternion_from_tool_axis(tool_axis)
        o = target.pose.orientation
        o.x, o.y, o.z, o.w = q
        request.target = target
        return _ServiceStep(self._ik, request, _arm_goal_result, 'ComputeArmGoal')

    def snapshot(self) -> ArmSnapshot:
        """
        Return the latest ArmStatus with its age (inf if none).

        Returns
        -------
        ArmSnapshot
            Latest status snapshot including its age [s].

        """
        with self._lock:
            msg, received_s = self._status, self._received_s
        if msg is None:
            return ArmSnapshot(False, False, math.inf)
        return ArmSnapshot(msg.in_transport_posture, msg.moving, time.monotonic() - received_s)


class RosBaseClient(BaseClient):
    """BaseClient over MoveBase / BaseStatus and the base watchdog reset service."""

    def __init__(self, node: Node, move_base_action: str, base_status_topic: str,
                 base_reset_service: str) -> None:
        """
        Create the action client, the status subscription and the reset client.

        Parameters
        ----------
        node
            Owning node (task_server).
        move_base_action
            MoveBase action name.
        base_status_topic
            BaseStatus topic name.
        base_reset_service
            Trigger service of base_interface that clears its latched watchdog.

        """
        group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._status: BaseStatus | None = None
        self._received_s = 0.0
        self._move = ActionClient(node, MoveBase, move_base_action, callback_group=group)
        node.create_subscription(BaseStatus, base_status_topic, self._on_status, 10,
                                 callback_group=group)
        self._reset = node.create_client(Trigger, base_reset_service, callback_group=group)

    def _on_status(self, msg: BaseStatus) -> None:
        """
        Store the latest BaseStatus with its monotonic receive time.

        Parameters
        ----------
        msg
            Incoming BaseStatus.

        """
        with self._lock:
            self._status, self._received_s = msg, time.monotonic()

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
        msg = MoveBase.Goal()
        msg.frame_id = frame_id
        msg.x, msg.y, msg.yaw = float(goal.x), float(goal.y), float(goal.yaw)
        return _ActionStep(self._move, msg, _move_base_result, 'MoveBase')

    def snapshot(self) -> BaseSnapshot:
        """
        Return the latest BaseStatus with its age (inf if none).

        Returns
        -------
        BaseSnapshot
            Latest status snapshot including its age [s].

        """
        with self._lock:
            msg, received_s = self._status, self._received_s
        if msg is None:
            return BaseSnapshot(Pose2D(0.0, 0.0, 0.0), '', False, False, False, math.inf)
        return BaseSnapshot(Pose2D(msg.x, msg.y, msg.yaw), msg.header.frame_id, msg.moving,
                            msg.estop, msg.watchdog_tripped, time.monotonic() - received_s)

    def reset_watchdog(self) -> Result:
        """
        Call the base reset service and wait at most BASE_RESET_TIMEOUT_S for the answer.

        Returns
        -------
        Result
            Ok() if base_interface cleared its watchdog, else Refused(its message, or why
            there was no answer).

        """
        if not self._reset.wait_for_service(timeout_sec=BASE_RESET_TIMEOUT_S):
            return Refused('base reset service not available')
        done = threading.Event()
        future = self._reset.call_async(Trigger.Request())
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(BASE_RESET_TIMEOUT_S) or future.result() is None:
            return Refused(f'base reset service did not answer within {BASE_RESET_TIMEOUT_S} s')
        response = future.result()
        return Ok() if response.success else Refused(response.message)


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
        self._params = self._load_parameters()
        p = self._params
        valid = validate_config(p, str(p.get('target', '')))
        missing = [name for name in REQUIRED_NUMBERS if not isinstance(p.get(name), (int, float))
                   or isinstance(p.get(name), bool)]
        problems = ([] if valid.ok else valid.reason.splitlines()) + [
            f'{name} is missing or not a number' for name in missing]
        if problems:
            raise ValueError('task_server refuses to start:\n' + '\n'.join(problems))

        self._lock = threading.Lock()
        self._finished = threading.Event()
        self._task_id = ''
        self._heartbeat_seq = 0
        self._last_state = State.IDLE
        self._status_timeout_s = float(p['task.status_timeout_s'])
        self._operator_lock = threading.Lock()
        self._operator_received_s: float | None = None
        self._arm_client = arm_client or RosArmClient(
            self, p['centaurus.move_arm_action'], p['centaurus.compute_arm_goal_service'],
            p['centaurus.arm_status_topic'], p['arm.base_frame'])
        self._base_client = base_client or RosBaseClient(
            self, p['centaurus.move_base_action'], p['centaurus.base_status_topic'],
            p['centaurus.base_reset_service'])
        splitter = SplitterConfig(
            standoff_m=float(p['splitter.standoff_m']),
            arm_base_x_m=float(p['splitter.arm_base_x_m']),
            arm_base_y_m=float(p['splitter.arm_base_y_m']),
            arm_base_height_m=float(p['splitter.ridgeback_top_height_m'])
            + float(p['splitter.t_mount_m']),
            reach_m=float(p['splitter.reach_m']),
            z_min_m=float(p['splitter.z_min_m']),
            z_max_m=float(p['splitter.z_max_m']))
        config = RunnerConfig(
            arm_transport_duration_s=float(p['task.arm_transport_duration_s']),
            arm_reach_duration_s=float(p['task.arm_reach_duration_s']),
            arm_step_timeout_s=float(p['task.arm_step_timeout_s']),
            base_step_timeout_s=float(p['task.base_step_timeout_s']))
        self._runner = TaskRunner(self._arm_client, self._base_client, splitter,
                                  SafetySupervisor(self._status_timeout_s,
                                                   float(p['task.operator_heartbeat_timeout_s'])),
                                  config, clock=time.monotonic,
                                  operator_heartbeat_age=self._operator_heartbeat_age)
        self._create_interfaces()
        self.create_timer(1.0 / TICK_RATE_HZ, self._on_tick, callback_group=self._group)
        self.create_timer(1.0 / float(p['task.status_rate_hz']), self._publish_status,
                          callback_group=self._group)
        self.create_timer(1.0 / float(p['task.heartbeat_rate_hz']), self._publish_heartbeat,
                          callback_group=self._group)

    def _load_parameters(self) -> dict:
        """
        Declare all centaurus.*, task.*, splitter.*, arm.*, base.* parameters; return them flat.

        Every parameter is declared without a default (dynamic typing): a value missing from the
        target YAML stays absent and is reported by the validation, never filled in silently.

        Returns
        -------
            Dict dotted key -> value for config_schema.validate_config (absent keys omitted).

        """
        params = {}
        descriptor = ParameterDescriptor(dynamic_typing=True)
        for name in NAME_PARAMETERS + FLAG_PARAMETERS + NUMBER_PARAMETERS + LIST_PARAMETERS:
            value = self.declare_parameter(name, None, descriptor).value
            if value is not None:
                params[name] = list(value) if name in LIST_PARAMETERS else value
        return params

    def _create_interfaces(self) -> None:
        """Create the ExecuteTask server, TaskStatus and Heartbeat publishers, reset service."""
        p = self._params
        self._group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self, ExecuteTask, p['centaurus.execute_task_action'],
            execute_callback=self._execute_task, goal_callback=self._on_execute_goal,
            cancel_callback=self._on_execute_cancel, callback_group=self._group)
        self._status_pub = self.create_publisher(TaskStatus, p['centaurus.task_status_topic'], 10)
        heartbeat_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._heartbeat_pub = self.create_publisher(Heartbeat, p['centaurus.heartbeat_topic'],
                                                    heartbeat_qos)
        self.create_subscription(Heartbeat, p['centaurus.operator_heartbeat_topic'],
                                 self._on_operator_heartbeat, heartbeat_qos,
                                 callback_group=self._group)
        self.create_service(Trigger, p['centaurus.reset_service'], self._on_reset,
                            callback_group=self._group)

    def _on_execute_goal(self, goal: ExecuteTask.Goal) -> GoalResponse:
        """
        Accept a goal only in IDLE without pending reset; else REJECT (reason logged).

        DONE / FAILED are accepted too: they return to IDLE on the next tick, and the execute
        callback waits for that. Every other refusal (unreachable target, stale status, ...) is
        reported through the result reason, not by rejecting.

        Parameters
        ----------
        goal
            Incoming ExecuteTask goal.

        Returns
        -------
        GoalResponse
            GoalResponse.ACCEPT in IDLE without pending reset, else REJECT.

        """
        expected = self._params['centaurus.task_frame_id']
        if goal.target.header.frame_id != expected:
            self.get_logger().warn('ExecuteTask rejected: target frame '
                                   f"'{goal.target.header.frame_id}' is not '{expected}'")
            return GoalResponse.REJECT
        with self._lock:
            snap = self._runner.snapshot()
        if snap.reset_required or snap.state not in (State.IDLE, State.DONE, State.FAILED):
            self.get_logger().warn(f'ExecuteTask rejected in {snap.state.value}'
                                   + (': manual reset required (SR-4)'
                                      if snap.reset_required else ''))
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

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
        with self._lock:
            self._runner.cancel('operator cancel')
            if self._runner.snapshot().finished:
                self._finished.set()
        return CancelResponse.ACCEPT

    def _wait(self, predicate, timeout_s: float) -> bool:
        """
        Wait (sleeping) until predicate() is true or timeout_s passed.

        Parameters
        ----------
        predicate
            Condition to wait for.
        timeout_s
            Maximum wait [s].

        Returns
        -------
        bool
            True if the condition became true.

        """
        deadline = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() > deadline or not self.context.ok():
                return False
            time.sleep(0.02)
        return True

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
        result = ExecuteTask.Result()
        q = goal_handle.request.target.pose.orientation
        position = goal_handle.request.target.pose.position
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not abs(norm - 1.0) <= UNIT_QUATERNION_TOLERANCE:
            goal_handle.abort()
            result.reason = (f'target orientation is not a unit quaternion (|q| = {norm:.3f}), '
                             'tool axis undefined (FR-3)')
            return result
        mode = goal_handle.request.mode
        if mode == MODE_BASE_ONLY:
            parsed = base_only_target((position.x, position.y, position.z),
                                      (q.x, q.y, q.z, q.w))
            if not parsed.ok:
                goal_handle.abort()
                result.reason = parsed.reason
                return result
            target = parsed.value
        elif mode == MODE_FULL:
            target = TaskTarget((position.x, position.y, position.z),
                                tool_axis_from_quaternion(q.x, q.y, q.z, q.w))
        else:
            goal_handle.abort()
            result.reason = (f"unknown ExecuteTask mode '{mode}': use '' (full task) or "
                             f"'{MODE_BASE_ONLY}' (ADR-015)")
            return result

        def idle() -> bool:
            with self._lock:
                return self._runner.snapshot().state is State.IDLE

        def statuses_received() -> bool:
            return (math.isfinite(self._arm_client.snapshot().age_s)
                    and math.isfinite(self._base_client.snapshot().age_s)
                    and math.isfinite(self._operator_heartbeat_age()))

        # Right after start-up or right after the previous result the runner may not be ready
        # yet: wait at most status_timeout_s for IDLE and for the first ArmStatus / BaseStatus.
        self._wait(idle, self._status_timeout_s)
        self._wait(statuses_received, self._status_timeout_s)
        with self._lock:
            submitted = self._runner.submit(target)
            if submitted.ok:
                self._finished.clear()
                self._task_id = bytes(goal_handle.goal_id.uuid).hex()
        if not submitted.ok:
            goal_handle.abort()
            result.reason = submitted.reason
            return result

        while self.context.ok():
            finished = self._finished.wait(timeout=FEEDBACK_PERIOD_S)
            with self._lock:
                snap = self._runner.snapshot()
            if finished or snap.finished:
                break
            feedback = ExecuteTask.Feedback()
            feedback.state = snap.state.value
            feedback.step = snap.step
            feedback.remaining_distance_m = float(snap.remaining_distance_m)
            goal_handle.publish_feedback(feedback)
        with self._lock:
            snap = self._runner.snapshot()
        result.success = bool(snap.success)
        result.reason = '' if snap.success else snap.message
        result.position_error_m = float(snap.position_error_m)
        result.orientation_error_deg = float(snap.orientation_error_deg)
        if snap.vr2_note:
            self.get_logger().info(snap.vr2_note)
        if snap.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _on_tick(self) -> None:
        """Timer: runner.tick(); publish TaskStatus at once on every state change."""
        with self._lock:
            snap = self._runner.tick()
            if snap.finished:
                self._finished.set()
            changed = snap.state is not self._last_state
            self._last_state = snap.state
        if changed:
            self._publish_status()

    def _publish_status(self) -> None:
        """Publish TaskStatus from the latest snapshot (every state, >= 1 Hz)."""
        with self._lock:
            snap = self._runner.snapshot()
            task_id = self._task_id
        msg = TaskStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = snap.state.value
        msg.step = snap.step
        msg.task_id = task_id
        msg.message = snap.message
        msg.reset_required = bool(snap.reset_required)
        self._status_pub.publish(msg)

    def _on_operator_heartbeat(self, _msg: Heartbeat) -> None:
        """
        Remember when the latest operator heartbeat arrived (own monotonic clock, no stamps).

        Parameters
        ----------
        _msg
            Incoming Heartbeat (content unused; only its arrival counts).

        """
        with self._operator_lock:
            self._operator_received_s = time.monotonic()

    def _operator_heartbeat_age(self) -> float:
        """
        Return the age of the latest operator heartbeat [s]; inf if none arrived yet.

        Returns
        -------
        float
            Age [s] measured with this machine's monotonic clock (no clock sync needed).

        """
        with self._operator_lock:
            received = self._operator_received_s
        return math.inf if received is None else time.monotonic() - received

    def _publish_heartbeat(self) -> None:
        """Publish Heartbeat(seq + 1) for the base watchdog (SR-5)."""
        self._heartbeat_seq = (self._heartbeat_seq + 1) % 2**32
        msg = Heartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.seq = self._heartbeat_seq
        self._heartbeat_pub.publish(msg)

    def _on_reset(self, request: Trigger.Request,
                  response: Trigger.Response) -> Trigger.Response:
        """
        Operator reset (SR-4): leave STOP and clear a latched base watchdog (SR-5).

        Success from STOP with both robots standing still, and also in IDLE when the base
        watchdog is tripped (base_interface start or e-stop; every task is refused until then).
        The latest ArmStatus / BaseStatus may still say 'moving' right after the robots
        stopped, so a reset in STOP is retried for at most status_timeout_s. The base is asked
        without the node lock (RosBaseClient.reset_watchdog waits up to BASE_RESET_TIMEOUT_S).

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
        deadline = time.monotonic() + self._status_timeout_s
        while True:
            with self._lock:
                result = self._runner.reset_task()
                in_stop = self._runner.snapshot().state is State.STOP
            if result.ok or not in_stop or time.monotonic() > deadline:
                break
            time.sleep(0.05)
        if result.ok:
            # outside the node lock: may wait for base_interface; ticks and heartbeats go on
            result = self._runner.clear_base_watchdog()
        response.success = result.ok
        response.message = 'reset: IDLE' if result.ok else result.reason
        return response


def main(args: list[str] | None = None) -> None:
    """
    Start task_server with a MultiThreadedExecutor (console script 'task_server').

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    try:
        node = TaskServerNode()
    except ValueError as error:
        rclpy.logging.get_logger('task_server').fatal(str(error))
        rclpy.try_shutdown()
        raise SystemExit(1)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
