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
ROS 2 node arm_interface: the only sender of arm trajectories (SD5.2, FR-5, FR-6, SR-3, SR-6).

Owner role: arm motion layer (Lartey).

What it does:
    Thin wrapper around centaurus_arm.core. Accepts MoveArm goals (named pose or 7 joint angles),
    refuses them with a reason if they violate a limit (duration < 8 s, joint limits, unverified
    poses), sends a FollowJointTrajectory goal to the arm controller and reports success ONLY after
    the controller confirms (FR-5). Serves ComputeArmGoal through the injected IkBackend and
    publishes ArmStatus with the transport-posture flag used by the SR-6 interlock.

Called by: task_server (MoveArm, ComputeArmGoal), operator scenario scripts, base_interface and
    task_server (ArmStatus subscribers).
Calls: arm controller (sim: arm_0_joint_trajectory_controller, real: Kortex driver — name TODO
    VERIFY), IkBackend (MoveIt or numeric).

Node interfaces (names are parameters from the target YAML; never hard-coded):
    Action server   centaurus.move_arm_action          centaurus_interfaces/action/MoveArm
                    (/centaurus/arm/move_arm), default action QoS (reliable)
    Service server  centaurus.compute_arm_goal_service centaurus_interfaces/srv/ComputeArmGoal
                    (/centaurus/arm/compute_arm_goal), default service QoS
    Publisher       centaurus.arm_status_topic         centaurus_interfaces/msg/ArmStatus
                    (/centaurus/arm/status), QoS reliable, depth 10, arm.status_rate_hz
    Subscription    arm.joint_states_topic             sensor_msgs/msg/JointState,
                    QoS reliable, depth 10 (TODO VERIFY name in sim and on hardware)
    Action client   arm.trajectory_action              control_msgs/action/FollowJointTrajectory,
                    default action QoS

    Subscription    arm.robot_description_topic        std_msgs/msg/String,
                    QoS reliable + TRANSIENT_LOCAL, depth 1 (joint limits, numeric IK chain)
    Service client  arm.state_validity_service         moveit_msgs/srv/GetStateValidity
                    ('' = path not checked; MoveArm.Result.path_checked = false)

Parameters read: arm.* and centaurus.* from common.yaml, <target>.yaml, named_poses.yaml.

Behaviour decided 19 Nov (docs/DECISIONS_2026-11-19.md):
    * A MoveArm goal / ComputeArmGoal request waits up to INPUT_GRACE_S for the robot description
      and a fresh complete arm joint state (start-up race), then is refused with the reason.
    * Before a move, the joint path the controller drives (core.joint_path.interpolate, one
      sample per PATH_STEP_RAD of the largest joint change) is checked collision-free with
      MoveIt check_state_validity (FR-6); a colliding sample refuses the goal naming the links.
      Without the service the move still runs and the result says path_checked = false.
    * The achieved end-effector pose is computed from the first complete joint state received
      after the controller confirmed (waits at most POSE_WAIT_S).

Deliberately NOT done here: no task sequencing (task_server), no frame transformation from the task
    frame (task_server sends targets already in arm.base_frame), no base commands, and no
    trajectories from MoveIt plans (the retired eps_mirror path).

Units and frames: joint angles [rad], durations [s]; ComputeArmGoal targets in arm.base_frame [m].
"""

from dataclasses import dataclass
import math
import threading
import time

from builtin_interfaces.msg import Duration
from centaurus_arm.core.ik_backend import IkBackend, IkRequest, NumericIkBackend
from centaurus_arm.core.joint_path import (continuous_mask, effective_goal, half_turn_problem,
                                           interpolate)
from centaurus_arm.core.kinematics import chain_from_urdf
from centaurus_arm.core.limits import (check_joint_count, check_move_duration,
                                       check_move_limits, check_soft_inside_description,
                                       soft_limits_from_deg)
from centaurus_arm.core.link_check import joint_state_problem
from centaurus_arm.core.named_poses import load_named_poses, select_pose
from centaurus_arm.core.result import Ok, Refused, Result
from centaurus_arm.core.transport_check import arrival_problem, is_in_transport_posture
from centaurus_arm.core.urdf_limits import joint_limits_from_urdf
from centaurus_interfaces.action import MoveArm
from centaurus_interfaces.msg import ArmStatus
from centaurus_interfaces.srv import ComputeArmGoal
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetStateValidity
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

INPUT_GRACE_S = 2.0        # a request waits this long for the description / fresh joint state
INPUT_POLL_S = 0.05        # poll period while waiting
SERVER_WAIT_S = 2.0        # wait for the controller action server
PATH_STEP_RAD = 0.05       # one path sample per this change of the largest moving joint
PATH_MAX_SAMPLES = 200     # upper bound of path samples
VALIDITY_TIMEOUT_S = 1.0   # timeout of one check_state_validity call
POSE_WAIT_S = 0.5          # wait for a joint state newer than the controller result
ARRIVAL_POLL_S = 0.02      # poll period of the arrival check after the controller result (FR-5)
FEEDBACK_PERIOD_S = 0.2    # MoveArm feedback period
RESULT_MARGIN_S = 30.0     # the controller must report within duration + this, else cancel
ARM_JOINTS = 7


@dataclass(frozen=True)
class ArmConfig:
    """
    Validated parameters of arm_interface.

    Attributes
    ----------
    move_arm_action
        MoveArm action name (centaurus.move_arm_action).
    compute_arm_goal_service
        ComputeArmGoal service name.
    arm_status_topic
        ArmStatus topic name.
    trajectory_action
        Controller FollowJointTrajectory action (arm.trajectory_action).
    joint_states_topic
        JointState topic (arm.joint_states_topic, TODO VERIFY).
    joint_names
        The 7 controller joint names, built from arm.joint_prefix + 'joint_1..7'.
    min_move_duration_s
        Minimum movement duration [s] (8.0, SR-3).
    transport_tolerance_rad
        Per-joint tolerance of the transport check [rad].
    arrival_tolerance_rad
        Per-joint tolerance of the arrival check after the controller result [rad] (FR-5).
    arrival_timeout_s
        How long the measured joints may take to reach the goal after the controller result [s].
    status_rate_hz
        ArmStatus rate [Hz].
    named_poses_verified
        arm.named_poses_verified (VR-1 gate).
    joint_state_timeout_s
        arm.joint_state_timeout_s [s]: older complete joint state = Kinova link lost (SR-5).
    half_turn_margin_rad
        arm.half_turn_margin_rad [rad]: refuse a near half turn of a continuous joint (ADR-011).
    robot_description_topic
        arm.robot_description_topic: URDF the arm runs with, source of the joint limits.
    soft_joint_lower_deg
        arm.soft_joint_lower_deg [deg]: software lower joint limits (Kortex Web App, 19 Nov).
    soft_joint_upper_deg
        arm.soft_joint_upper_deg [deg]: software upper joint limits (Kortex Web App, 19 Nov).
    base_frame
        arm.base_frame: frame of ComputeArmGoal targets and of the reported pose.
    tip_link
        arm.tip_link: end-effector link (end of the numeric IK chain).
    ik_backend
        arm.ik_backend: 'moveit' or 'numeric' (used only when no backend is injected).
    ik_service
        arm.ik_service: MoveIt GetPositionIK ('' allowed only for the numeric backend).
    fk_service
        arm.fk_service: MoveIt GetPositionFK ('' = no reported pose with MoveIt).
    moveit_group
        arm.moveit_group: MoveIt planning group (IK and state validity).
    state_validity_service
        arm.state_validity_service: MoveIt GetStateValidity ('' = path not checked, FR-6).
    ik_roll_samples
        arm.ik_roll_samples: roll angles tried about the tool axis (MoveIt).
    ik_timeout_s
        arm.ik_timeout_s [s]: MoveIt IK timeout per roll angle.
    ik_fallback_roll_samples
        arm.ik_fallback_roll_samples: finer roll grid after all coarse angles failed (0 = none).
    reach_m
        arm.reach_m [m]: reach of the numeric IK.
    named_poses
        Named joint poses [rad] from named_poses.yaml (arm.named_pose_names, arm.named_poses.*).

    """

    move_arm_action: str
    compute_arm_goal_service: str
    arm_status_topic: str
    trajectory_action: str
    joint_states_topic: str
    joint_names: tuple[str, ...]
    min_move_duration_s: float
    transport_tolerance_rad: float
    arrival_tolerance_rad: float
    arrival_timeout_s: float
    status_rate_hz: float
    named_poses_verified: bool
    joint_state_timeout_s: float
    half_turn_margin_rad: float
    robot_description_topic: str
    soft_joint_lower_deg: tuple[float, ...]
    soft_joint_upper_deg: tuple[float, ...]
    base_frame: str
    tip_link: str
    ik_backend: str
    ik_service: str
    fk_service: str
    moveit_group: str
    state_validity_service: str
    ik_roll_samples: int
    ik_timeout_s: float
    ik_fallback_roll_samples: int
    reach_m: float
    named_poses: dict


class ArmInterfaceNode(Node):
    """Node 'arm_interface' (see module docstring for all interfaces and QoS)."""

    def __init__(self, ik_backend: IkBackend | None = None, **node_kwargs) -> None:
        """
        Declare parameters, build the config and create all interfaces.

        Parameters
        ----------
        ik_backend
            IK implementation to use; None = create it from arm.ik_backend
            ('moveit' -> MoveItIkBackend, 'numeric' -> NumericIkBackend). Tests inject a fake.
        **node_kwargs
            Passed to rclpy Node (context, parameter_overrides, namespace).

        Raises
        ------
        ValueError
            If the configuration is invalid (e.g. empty trajectory_action) — the node
            refuses to start instead of guessing a name.

        """
        super().__init__('arm_interface', **node_kwargs)
        self._config = self._load_config()
        c = self._config
        self._poses = load_named_poses(c.named_poses, ARM_JOINTS)
        self._soft = soft_limits_from_deg(c.soft_joint_lower_deg, c.soft_joint_upper_deg)
        self._lock = threading.RLock()
        self._group = ReentrantCallbackGroup()
        self._joints: tuple[float, ...] | None = None
        self._joints_rx_s: float | None = None
        self._joints_stamp = None
        self._description: tuple[tuple[float, ...], tuple[float, ...]] | None = None
        self._description_problem = 'robot description not received yet'
        self._active = False
        self._controller_handle = None
        self._last_error = ''
        self._silent_reason: str | None = None
        self._ik_backend = ik_backend if ik_backend is not None else self._make_backend()
        # the backend skips IK solutions this node would refuse as a near half turn (ADR-011)
        self._ik_backend.set_half_turn_margin(c.half_turn_margin_rad)
        self._create_interfaces()
        self._status_timer = self.create_timer(1.0 / c.status_rate_hz, self._publish_status,
                                               callback_group=self._group)
        self.get_logger().info(
            f'arm_interface ready: controller {c.trajectory_action}, IK {self._ik_backend.name}, '
            f"path check {c.state_validity_service or 'off'}")

    def _make_backend(self) -> IkBackend:
        """
        Create the IK backend named by arm.ik_backend.

        Returns
        -------
        IkBackend
            MoveItIkBackend or NumericIkBackend.

        Raises
        ------
        ValueError
            Unknown backend name or an empty MoveIt service name (TODO VERIFY).

        """
        c = self._config
        if c.ik_backend == 'moveit':
            if not c.ik_service or not c.moveit_group:
                raise ValueError('arm.ik_backend is moveit but arm.ik_service or arm.moveit_group '
                                 'is empty (TODO VERIFY)')
            from centaurus_arm.moveit_ik_backend import MoveItIkBackend
            return MoveItIkBackend(self, c.ik_service, c.moveit_group, c.tip_link, c.base_frame,
                                   c.joint_names, c.ik_roll_samples, c.ik_timeout_s,
                                   fk_service_name=c.fk_service,
                                   fallback_roll_samples=c.ik_fallback_roll_samples)
        if c.ik_backend == 'numeric':
            lower, upper = self._soft
            return NumericIkBackend(c.reach_m, lower, upper)
        raise ValueError(f"arm.ik_backend = '{c.ik_backend}': expected 'moveit' or 'numeric'")

    def _load_config(self) -> ArmConfig:
        """
        Declare and read all parameters and return a validated ArmConfig.

        Returns
        -------
            The ArmConfig.

        Raises
        ------
        ValueError
            On missing or empty names, min_move_duration_s < 8.0, or a negative
            tolerance.

        """
        descriptor = ParameterDescriptor(dynamic_typing=True)
        problems = []

        def get(name, kind, required=True):
            value = self.declare_parameter(name, None, descriptor).value
            if kind == 'name':
                if value is None and not required:
                    return ''  # optional service: '' = feature off
                if not isinstance(value, str) or (required and not value.strip()):
                    problems.append(f'{name} is missing or empty (TODO VERIFY)')
                    return ''
                return value
            if kind == 'flag':
                if not isinstance(value, bool):
                    problems.append(f'{name} = {value!r} must be true or false')
                    return False
                return value
            if kind == 'list':
                if not isinstance(value, (list, tuple)) or len(value) != ARM_JOINTS:
                    problems.append(f'{name} = {value!r} must be {ARM_JOINTS} numbers')
                    return (0.0,) * ARM_JOINTS
                return tuple(float(v) for v in value)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or \
                    not math.isfinite(value) or value <= 0:
                if required:
                    problems.append(f'{name} = {value!r} is missing or not a positive number')
                return 0.0
            return value

        prefix = self.declare_parameter('arm.joint_prefix', None, descriptor).value
        if not isinstance(prefix, str):
            problems.append('arm.joint_prefix is missing (TODO VERIFY)')
            prefix = ''
        if get('arm.joint_prefix_verified', 'flag') is not True:
            problems.append('arm.joint_prefix not verified: set arm.joint_prefix_verified '
                            '(TODO VERIFY)')
        backend = get('arm.ik_backend', 'name')
        moveit = backend == 'moveit'
        names = self.declare_parameter('arm.named_pose_names', None, descriptor).value
        poses = {}
        if not isinstance(names, (list, tuple)) or not names:
            problems.append('arm.named_pose_names is missing (named_poses.yaml)')
        else:
            for pose in names:
                values = self.declare_parameter(f'arm.named_poses.{pose}', None, descriptor).value
                if values is None:
                    problems.append(f'arm.named_poses.{pose} is missing')
                else:
                    poses[pose] = list(values)
        config = ArmConfig(
            move_arm_action=get('centaurus.move_arm_action', 'name'),
            compute_arm_goal_service=get('centaurus.compute_arm_goal_service', 'name'),
            arm_status_topic=get('centaurus.arm_status_topic', 'name'),
            trajectory_action=get('arm.trajectory_action', 'name'),
            joint_states_topic=get('arm.joint_states_topic', 'name'),
            joint_names=tuple(f'{prefix}joint_{i}' for i in range(1, ARM_JOINTS + 1)),
            min_move_duration_s=float(get('arm.min_move_duration_s', 'number')),
            transport_tolerance_rad=float(get('arm.transport_tolerance_rad', 'number')),
            arrival_tolerance_rad=float(get('arm.arrival_tolerance_rad', 'number')),
            arrival_timeout_s=float(get('arm.arrival_timeout_s', 'number')),
            status_rate_hz=float(get('arm.status_rate_hz', 'number')),
            named_poses_verified=get('arm.named_poses_verified', 'flag'),
            joint_state_timeout_s=float(get('arm.joint_state_timeout_s', 'number')),
            half_turn_margin_rad=float(get('arm.half_turn_margin_rad', 'number')),
            robot_description_topic=get('arm.robot_description_topic', 'name'),
            soft_joint_lower_deg=get('arm.soft_joint_lower_deg', 'list'),
            soft_joint_upper_deg=get('arm.soft_joint_upper_deg', 'list'),
            base_frame=get('arm.base_frame', 'name'),
            tip_link=get('arm.tip_link', 'name'),
            ik_backend=backend,
            ik_service=get('arm.ik_service', 'name', required=False),
            fk_service=get('arm.fk_service', 'name', required=False),
            moveit_group=get('arm.moveit_group', 'name', required=False),
            state_validity_service=get('arm.state_validity_service', 'name', required=False),
            ik_roll_samples=int(get('arm.ik_roll_samples', 'number', required=moveit) or 1),
            ik_timeout_s=float(get('arm.ik_timeout_s', 'number', required=moveit) or 1.0),
            ik_fallback_roll_samples=int(get('arm.ik_fallback_roll_samples', 'number',
                                             required=False) or 0),
            reach_m=float(get('arm.reach_m', 'number')),
            named_poses=poses)
        if config.min_move_duration_s < 8.0:
            problems.append(f'arm.min_move_duration_s = {config.min_move_duration_s} < 8.0 '
                            '(SR-3)')
        if config.state_validity_service and not config.moveit_group:
            problems.append('arm.state_validity_service is set but arm.moveit_group is empty')
        if problems:
            raise ValueError('arm_interface refuses to start:\n' + '\n'.join(problems))
        return config

    def _create_interfaces(self) -> None:
        """Create the action server, service server, publisher, subscription and action client."""
        c = self._config
        self._action_server = ActionServer(
            self, MoveArm, c.move_arm_action, execute_callback=self._execute_move_arm,
            goal_callback=self._on_move_arm_goal, cancel_callback=self._on_move_arm_cancel,
            callback_group=self._group)
        self._ik_service = self.create_service(ComputeArmGoal, c.compute_arm_goal_service,
                                               self._on_compute_arm_goal,
                                               callback_group=self._group)
        self._status_pub = self.create_publisher(ArmStatus, c.arm_status_topic, 10)
        self.create_subscription(JointState, c.joint_states_topic, self._on_joint_state, 10,
                                 callback_group=self._group)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, c.robot_description_topic, self._on_robot_description,
                                 latched, callback_group=self._group)
        self._controller = ActionClient(self, FollowJointTrajectory, c.trajectory_action,
                                        callback_group=self._group)
        self._validity = (self.create_client(GetStateValidity, c.state_validity_service,
                                             callback_group=self._group)
                          if c.state_validity_service else None)

    def _on_robot_description(self, msg: String) -> None:
        """
        Read the joint limits (and the numeric IK chain) from the robot description.

        Parameters
        ----------
        msg
            URDF XML.

        """
        c = self._config
        try:
            limits = joint_limits_from_urdf(msg.data, c.joint_names)
        except ValueError as error:
            self._set_description(None, f'robot description unusable: {error}')
            return
        inside = check_soft_inside_description(*self._soft, *limits)
        if not inside.ok:
            self._set_description(None, inside.reason)
            return
        if isinstance(self._ik_backend, NumericIkBackend):
            try:
                self._ik_backend.set_chain(chain_from_urdf(msg.data, c.base_frame, c.tip_link))
            except ValueError as error:
                self._set_description(None, f'numeric IK chain: {error}')
                return
        self._ik_backend.set_joint_limits(*self._soft)
        self._set_description(limits, '')

    def _set_description(self, limits, problem: str) -> None:
        """
        Store the description limits or the reason why they are unusable.

        Parameters
        ----------
        limits
            (lower, upper) [rad] of the robot description, or None.
        problem
            Reason for refusing every request; '' when the limits are usable.

        """
        with self._lock:
            self._description = limits
            self._description_problem = problem
        if problem:
            self.get_logger().error(f'arm_interface refuses every move: {problem}')
        else:
            self.get_logger().info('robot description received: joint limits in use')

    def _input_problem(self) -> str | None:
        """
        Return why no request can be served now (description, stale joint state), or None.

        Returns
        -------
        str | None
            Reason or None.

        """
        with self._lock:
            if self._description is None:
                return self._description_problem
            return joint_state_problem(self._joints_rx_s, time.monotonic(),
                                       self._config.joint_state_timeout_s)

    def _wait_for_inputs(self, goal_handle=None) -> str | None:
        """
        Wait up to INPUT_GRACE_S for the robot description and a fresh joint state.

        Parameters
        ----------
        goal_handle
            Goal whose cancel request ends the wait, or None.

        Returns
        -------
        str | None
            Remaining problem after the wait, or None.

        """
        deadline = time.monotonic() + INPUT_GRACE_S
        problem = self._input_problem()
        while problem and time.monotonic() < deadline:
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return 'cancelled'
            time.sleep(INPUT_POLL_S)
            problem = self._input_problem()
        return problem

    def _on_move_arm_goal(self, goal: MoveArm.Goal) -> GoalResponse:
        """
        Accept every syntactically valid goal; limit refusals are reported in the result.

        Parameters
        ----------
        goal
            Incoming MoveArm goal.

        Returns
        -------
            GoalResponse.ACCEPT, or REJECT while another arm goal is active (one at a time).

        """
        with self._lock:
            if self._active:
                self.get_logger().warning('MoveArm goal rejected: another arm goal is active')
                return GoalResponse.REJECT
            self._active = True
        return GoalResponse.ACCEPT

    def _on_move_arm_cancel(self, goal_handle) -> CancelResponse:
        """
        Accept cancel requests and cancel the controller goal immediately (FR-8).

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
            handle = self._controller_handle
        if handle is not None:
            handle.cancel_goal_async()
        return CancelResponse.ACCEPT

    def _execute_move_arm(self, goal_handle) -> MoveArm.Result:
        """
        Validate the goal, send the trajectory and wait for the controller result.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the MoveArm goal.

        Returns
        -------
            MoveArm.Result — success only if the controller reported SUCCESSFUL (FR-5); otherwise
            success = false with the refusal or controller error in reason.

        """
        try:
            return self._run_move_arm(goal_handle)
        finally:
            with self._lock:
                self._active = False
                self._controller_handle = None

    def _finish(self, goal_handle, success: bool, reason: str = '',
                path_checked: bool = False, pose=None) -> MoveArm.Result:
        """
        End the goal (succeed / canceled / abort) and build its result.

        Parameters
        ----------
        goal_handle
            The MoveArm goal.
        success
            Controller confirmed (FR-5).
        reason
            Refusal or failure reason.
        path_checked
            The path was checked collision-free (FR-6).
        pose
            PoseStamped of the tip after the move, or None.

        Returns
        -------
        MoveArm.Result
            The result message.

        """
        result = MoveArm.Result(success=success, reason=reason, path_checked=path_checked)
        if pose is not None:
            result.end_effector_pose = pose
        if success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        if reason:
            with self._lock:
                self._last_error = reason
            self.get_logger().warning(f'MoveArm: {reason}')
        return result

    def _run_move_arm(self, goal_handle) -> MoveArm.Result:
        """
        Check and run one MoveArm goal (see _execute_move_arm).

        Parameters
        ----------
        goal_handle
            The MoveArm goal.

        Returns
        -------
        MoveArm.Result
            The result message.

        """
        c = self._config
        goal = goal_handle.request
        duration = check_move_duration(float(goal.duration_s), c.min_move_duration_s)
        if not duration.ok:
            return self._finish(goal_handle, False, duration.reason)
        if goal.named_pose:
            picked = select_pose(self._poses, goal.named_pose, c.named_poses_verified)
            if not picked.ok:
                return self._finish(goal_handle, False, picked.reason)
            target = picked.value.positions
        else:
            counted = check_joint_count(list(goal.joint_positions), ARM_JOINTS)
            if not counted.ok:
                return self._finish(goal_handle, False, counted.reason)
            target = counted.value
        if not all(math.isfinite(q) for q in target):
            return self._finish(goal_handle, False, 'target contains a non-finite joint angle')
        problem = self._wait_for_inputs(goal_handle)
        if problem:
            return self._finish(goal_handle, False, problem)
        with self._lock:
            start = self._joints
            lower, upper = self._description
        limited = check_move_limits(start, target, *self._soft, lower, upper)
        if not limited.ok:
            return self._finish(goal_handle, False, limited.reason)
        mask = continuous_mask(lower, upper)
        half_turn = half_turn_problem(start, target, mask, c.half_turn_margin_rad)
        if half_turn:
            return self._finish(goal_handle, False, half_turn)
        path = self._check_path(start, target, mask)
        if not path.ok:
            return self._finish(goal_handle, False, path.reason)
        self.get_logger().info(
            'MoveArm: sending goal [deg] ' + ' '.join(f'{math.degrees(q):.1f}' for q in target)
            + f' in {float(goal.duration_s):.1f} s'
            + (f" (named pose '{goal.named_pose}')" if goal.named_pose else ''))
        sent = self._send_trajectory(tuple(target), float(goal.duration_s), goal_handle)
        if not sent.ok:
            return self._finish(goal_handle, False, sent.reason, path.value)
        problem = self._wait_for_arrival(tuple(target))
        if problem:
            return self._finish(goal_handle, False, problem, path.value)
        return self._finish(goal_handle, True, '', path.value, self._achieved_pose(sent.value))

    def _wait_for_arrival(self, target: tuple[float, ...]) -> str:
        """
        Wait until the MEASURED joints are within arm.arrival_tolerance_rad of the goal (FR-5).

        Parameters
        ----------
        target
            Commanded joint angles [rad].

        Returns
        -------
        str
            '' when arrived within arm.arrival_timeout_s; otherwise the reason. Joint states
            older than arm.joint_state_timeout_s give a reason naming SR-5 (Kinova link lost),
            so task_server stops with a manual reset.

        """
        c = self._config
        deadline = time.monotonic() + c.arrival_timeout_s
        problem = 'no arm joint states after the move'
        while True:
            now = time.monotonic()
            with self._lock:
                joints, rx_s = self._joints, self._joints_rx_s
            stale = joint_state_problem(rx_s, now, c.joint_state_timeout_s)
            if stale:
                problem = f'arm joint states lost after the move: {stale} (SR-5)'
            elif joints is not None:
                problem = arrival_problem(joints, target, c.arrival_tolerance_rad)
                if not problem:
                    return ''
            if now >= deadline:
                return problem
            time.sleep(ARRIVAL_POLL_S)

    def _check_path(self, start, target, mask) -> Result:
        """
        Check the joint path the controller drives with MoveIt check_state_validity (FR-6).

        Parameters
        ----------
        start
            Current joints [rad].
        target
            Commanded joints [rad].
        mask
            Continuous flag per joint.

        Returns
        -------
        Result
            Ok(True) checked and free, Ok(False) not checked (no service), Refused naming the
            first colliding sample and links.

        """
        if self._validity is None:
            return Ok(False)
        if not self._validity.wait_for_service(timeout_sec=VALIDITY_TIMEOUT_S):
            self.get_logger().warning('state validity service not available: path not checked')
            return Ok(False)
        largest = max(abs(g - s) for g, s in zip(effective_goal(start, target, mask), start))
        steps = max(2, min(PATH_MAX_SAMPLES, math.ceil(largest / PATH_STEP_RAD)))
        for index, sample in enumerate(interpolate(start, target, mask, steps)):
            request = GetStateValidity.Request(group_name=self._config.moveit_group)
            request.robot_state.is_diff = True
            request.robot_state.joint_state.name = list(self._config.joint_names)
            request.robot_state.joint_state.position = [float(q) for q in sample]
            response = self._call(self._validity, request, VALIDITY_TIMEOUT_S)
            if response is None:
                self.get_logger().warning('state validity call timed out: path not checked')
                return Ok(False)
            if not response.valid:
                links = sorted({f'{k.contact_body_1}-{k.contact_body_2}'
                                for k in response.contacts}) or ['(no contact details)']
                return Refused(f'path sample {index}/{steps} in collision: {", ".join(links)} '
                               '(FR-6)')
        return Ok(True)

    @staticmethod
    def _call(client, request, timeout_s: float):
        """
        Call a service and wait without spinning (the executor runs the response callback).

        Parameters
        ----------
        client
            rclpy service client.
        request
            Request message.
        timeout_s
            Wait limit [s].

        Returns
        -------
            The response, or None on timeout.

        """
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            future.cancel()
            return None
        return future.result()

    def _send_trajectory(self, positions: tuple[float, ...], duration_s: float,
                         goal_handle=None) -> Result:
        """
        Send a one-point trajectory to the controller and wait for its result.

        Parameters
        ----------
        positions
            7 joint angles [rad] (already checked).
        duration_s
            time_from_start of the single point [s] (>= 8 s).
        goal_handle
            MoveArm goal for feedback and cancel, or None.

        Returns
        -------
            Ok(monotonic time of the result) after error_code == SUCCESSFUL, else
            Refused(controller error_string).

        """
        if not self._controller.wait_for_server(timeout_sec=SERVER_WAIT_S):
            return Refused('arm controller not available')
        point = JointTrajectoryPoint(positions=list(positions), velocities=[0.0] * ARM_JOINTS)
        whole = int(duration_s)
        point.time_from_start = Duration(sec=whole, nanosec=int(round((duration_s - whole) * 1e9)))
        goal = FollowJointTrajectory.Goal(
            trajectory=JointTrajectory(joint_names=list(self._config.joint_names), points=[point]))
        accepted = threading.Event()
        send_future = self._controller.send_goal_async(goal)
        send_future.add_done_callback(lambda _: accepted.set())
        if not accepted.wait(SERVER_WAIT_S):
            return Refused('arm controller did not answer the goal')
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return Refused('arm controller rejected the trajectory')
        with self._lock:
            self._controller_handle = handle
        if goal_handle is not None and goal_handle.is_cancel_requested:
            handle.cancel_goal_async()
        finished = threading.Event()
        result_future = handle.get_result_async()
        result_future.add_done_callback(lambda _: finished.set())
        started = time.monotonic()
        while not finished.wait(FEEDBACK_PERIOD_S):
            elapsed = time.monotonic() - started
            if elapsed > duration_s + RESULT_MARGIN_S:
                handle.cancel_goal_async()
                return Refused(f'arm controller gave no result within {duration_s:.0f} + '
                               f'{RESULT_MARGIN_S:.0f} s; goal cancelled')
            if goal_handle is not None:
                goal_handle.publish_feedback(MoveArm.Feedback(progress=min(1.0,
                                                                           elapsed / duration_s)))
        wrapped = result_future.result()
        result = wrapped.result if wrapped is not None else None
        if goal_handle is not None and goal_handle.is_cancel_requested:
            return Refused('cancelled')
        if result is None:
            return Refused('arm controller returned no result')
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            return Refused(f'arm controller error {result.error_code}: {result.error_string}')
        return Ok(time.monotonic())

    def _achieved_pose(self, after_s: float):
        """
        Return the tip pose from the first joint state after after_s (FK), or None.

        Parameters
        ----------
        after_s
            Monotonic time of the controller result.

        Returns
        -------
            geometry_msgs/PoseStamped in arm.base_frame, or None if not available.

        """
        deadline = time.monotonic() + POSE_WAIT_S
        while time.monotonic() < deadline:
            with self._lock:
                if self._joints_rx_s is not None and self._joints_rx_s >= after_s:
                    break
            time.sleep(INPUT_POLL_S)
        with self._lock:
            joints, stamp = self._joints, self._joints_stamp
        if joints is None:
            return None
        pose = self._ik_backend.end_effector_pose(joints)
        if not pose.ok:
            self.get_logger().info(f'no end-effector pose in the result: {pose.reason}')
            return None
        msg = PoseStamped()
        msg.header.frame_id = self._config.base_frame
        if stamp is not None:
            msg.header.stamp = stamp
        (px, py, pz), (qx, qy, qz, qw) = pose.value
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = px, py, pz
        msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
        msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
        return msg

    def _on_compute_arm_goal(self, request: ComputeArmGoal.Request,
                             response: ComputeArmGoal.Response) -> ComputeArmGoal.Response:
        """
        Answer an IK request with the injected IkBackend (FR-3, FR-6).

        Parameters
        ----------
        request
            Target pose in arm.base_frame (tool axis = local +z).
        response
            Response to fill.

        Returns
        -------
            The response with success, reason and joint_positions.

        """
        target = request.target
        if target.header.frame_id != self._config.base_frame:
            response.success = False
            response.reason = (f"target frame '{target.header.frame_id}' is not the arm base "
                               f"frame '{self._config.base_frame}'")
            return response
        problem = self._wait_for_inputs()
        if problem:
            response.success, response.reason = False, problem
            return response
        q = target.pose.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if not abs(norm - 1.0) <= 1e-3:
            response.success = False
            response.reason = f'target orientation is not a unit quaternion (|q| = {norm:.4f})'
            return response
        x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        axis = (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))
        with self._lock:
            seed = self._joints
        p = target.pose.position
        solved = self._ik_backend.solve(IkRequest((p.x, p.y, p.z), axis, seed))
        response.success = solved.ok
        if solved.ok:
            response.joint_positions = [float(v) for v in solved.value]
        else:
            response.reason = f'IK failed: {solved.reason}'
        return response

    def _on_joint_state(self, msg: JointState) -> None:
        """
        Store the latest 7 arm joint angles (ordered by config.joint_names).

        Messages without all 7 arm joints (e.g. the wheel joints on the real robot, which arrive
        in separate messages on the same topic, 19 Nov) are ignored; no partial update.

        Parameters
        ----------
        msg
            Received message.

        """
        if len(msg.position) != len(msg.name):
            return
        by_name = dict(zip(msg.name, msg.position))
        try:
            joints = tuple(float(by_name[name]) for name in self._config.joint_names)
        except KeyError:
            return
        with self._lock:
            self._joints = joints
            self._joints_rx_s = time.monotonic()
            self._joints_stamp = msg.header.stamp

    def _publish_status(self) -> None:
        """Publish ArmStatus: in_transport_posture, moving, last_error (SR-6)."""
        with self._lock:
            joints, rx_s, stamp = self._joints, self._joints_rx_s, self._joints_stamp
            moving, last_error = self._active, self._last_error
        problem = joint_state_problem(rx_s, time.monotonic(), self._config.joint_state_timeout_s)
        if problem:
            if problem != self._silent_reason:
                self.get_logger().warning(f'ArmStatus silent (SR-5): {problem}')
                self._silent_reason = problem
            return
        if self._silent_reason is not None:
            self.get_logger().info('ArmStatus resumed: arm joint states fresh again')
            self._silent_reason = None
        msg = ArmStatus(moving=moving, last_error=last_error)
        if stamp is not None:
            msg.header.stamp = stamp
        msg.header.frame_id = self._config.base_frame
        # unverified poses are placeholders: never report transport posture from them (SR-6)
        msg.in_transport_posture = self._config.named_poses_verified and is_in_transport_posture(
            joints, self._poses['transport'].positions, self._config.transport_tolerance_rad)
        self._status_pub.publish(msg)


def main(args: list[str] | None = None) -> None:
    """
    Start arm_interface with a MultiThreadedExecutor (console script 'arm_interface').

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = ArmInterfaceNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
