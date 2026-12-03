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
ROS 2 node base_interface: the only publisher of base velocities (SD5.3, FR-4, SR-3/5/6, FR-8).

Owner role: base motion layer (SD5.3).

What it does:
    Thin wrapper around centaurus_base.core and the two seams. Accepts MoveBase goals, refuses them
    with a reason if the arm is not in the transport posture (SR-6, defence in depth) or the goal
    frame is not the frame of the PoseSource poses (ADR-007), drives the base with the injected
    MotionBackend on the pose from the injected PoseSource, reports success only within 10 cm and
    5 deg (FR-4) and returns the MEASURED stop pose (FR-7). It is the only owner of the base time
    limit (core.limits.base_time_limit_s); task_server keeps only a constant fallback timeout.
    A control timer evaluates the Watchdog every cycle and publishes zero velocity
    within the same cycle on cancel, stale odometry, missing heartbeat, e-stop, lost link or
    shutdown (FR-8, SR-5: stop within 1 s). Every stop is a burst of EXPLICIT zero commands for
    STOP_HOLD_S (the sim base keeps its last velocity when commands simply cease, ADR-012); while
    idle the node publishes nothing, so a joystick or other twist_mux input is not blocked.
    Commands are stamped with the node clock (sim time with use_sim_time) and sent every control
    cycle at base.control_rate_hz >= MIN_CONTROL_RATE_HZ (wheel controller reference_timeout
    0.1 s, Test #4). This node may run on the Ridgeback PC so that the stop
    still works when the Wi-Fi to the coordinator is lost.

    The watchdog LATCHES (SR-4): at start-up (no input yet) and after every e-stop or lost
    input. A new MoveBase goal or the reset service clears it, but only when every input is
    fresh and safe again; task_server's operator reset calls that service (lab 25 Nov 2026:
    otherwise every task stays refused with 'base watchdog tripped').

Called by: task_server (MoveBase, Heartbeat, watchdog reset), scenario scripts (MoveBase).
Calls: Ridgeback twist_mux input and odometry (names from the target YAML).

Node interfaces (names are parameters, never hard-coded):
    Action server  centaurus.move_base_action   centaurus_interfaces/action/MoveBase
                   (/centaurus/base/move_base), default action QoS
    Service        centaurus.base_reset_service std_srvs/srv/Trigger (/centaurus/base/reset):
                   clear the latched watchdog if all inputs are fresh and safe and no goal
                   is active; otherwise success false with the reason
    Publisher      centaurus.base_status_topic  centaurus_interfaces/msg/BaseStatus
                   (/centaurus/base/status), QoS reliable, depth 10, base.status_rate_hz
    Subscription   centaurus.heartbeat_topic    centaurus_interfaces/msg/Heartbeat
                   (/centaurus/heartbeat), QoS best effort, depth 1
    Subscription   centaurus.arm_status_topic   centaurus_interfaces/msg/ArmStatus
                   (/centaurus/arm/status), QoS reliable, depth 10
    Subscription   centaurus.operator_heartbeat_topic  centaurus_interfaces/msg/Heartbeat
                   (/centaurus/operator_heartbeat), QoS best effort, depth 1; optional ('' =
                   off). While a goal is active, an operator heartbeat older than
                   task.operator_heartbeat_timeout_s stops the base in the same control cycle
                   (core.operator_link, SR-5, 2 Dec 2026); no effect while idle
    Subscription   base.estop_topic             std_msgs/msg/Bool, QoS BEST EFFORT, depth 1
                   (sim/real <ns>/platform/emergency_stop; no publisher in sim)
    Subscription   base.wifi_topic              std_msgs/msg/Bool, QoS best effort, depth 1
                   (optional; real /r100_0135/platform/wifi_connected)
    Subscription   base.odom_topic              nav_msgs/msg/Odometry, reliable, depth 10
                   (inside OdometryPoseSource)
    Publisher      base.cmd_vel_topic           geometry_msgs/msg/TwistStamped, reliable,
                   depth 10 (own twist_mux input <ns>/centaurus/cmd_vel, ADR-006;
                   never the shared <ns>/cmd_vel, never platform/cmd_vel)

Deliberately NOT done here: no target splitting or task sequencing (task_server), no task-frame
    conversion (task_server, ADR-007), no arm commands, no Nav2/AMCL (out of scope), no
    localisation.

Units and frames: m, rad, m/s, rad/s, s; MoveBase goals, results and poses in the odometry frame
    (frame_id of the PoseSource samples, 'odom' in the sim), commands in the body frame.
"""

from dataclasses import dataclass, fields
import math
import threading
import time

from centaurus_base.core.arm_interlock import ArmStatusSample, check_arm_interlock
from centaurus_base.core.controller import ControllerGains, Twist2D, VelocityLimits, ZERO_TWIST
from centaurus_base.core.geometry import Pose2D, wrap_angle
from centaurus_base.core.goal_check import goal_error, GoalTolerance
from centaurus_base.core.limits import base_time_limit_s, check_configured_limits
from centaurus_base.core.operator_link import check_operator_link
from centaurus_base.core.watchdog import Watchdog, WatchdogConfig, WatchdogVerdict
from centaurus_base.motion_backend import BackendStatus, CmdVelBackend, MotionBackend
from centaurus_base.pose_source import OdometryPoseSource, PoseSource
from centaurus_interfaces.action import MoveBase
from centaurus_interfaces.msg import ArmStatus, BaseStatus, Heartbeat
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

MIN_CONTROL_RATE_HZ = 20.0  # wheel controller reference_timeout 0.1 s (Test #4) -> >= 20 Hz
STOP_HOLD_S = 1.0           # explicit zero commands after every stop (ADR-012: no implicit stop)
FEEDBACK_PERIOD_S = 0.2     # MoveBase feedback period
INPUT_POLL_S = 0.05         # poll period while a new goal waits for its inputs
NAME_FIELDS = ('move_base_action', 'base_status_topic', 'heartbeat_topic', 'arm_status_topic',
               'base_reset_service', 'cmd_vel_topic', 'cmd_frame_id', 'odom_topic')
OPTIONAL_NAME_FIELDS = ('estop_topic', 'wifi_topic',  # '' = input not available / not used
                        'operator_heartbeat_topic')
SECTION = {'move_base_action': 'centaurus', 'base_status_topic': 'centaurus',
           'heartbeat_topic': 'centaurus', 'arm_status_topic': 'centaurus',
           'base_reset_service': 'centaurus', 'operator_heartbeat_topic': 'centaurus',
           'operator_heartbeat_timeout_s': 'task'}  # others: base.*


@dataclass(frozen=True)
class BaseConfig:
    """
    Validated parameters of base_interface.

    Attributes
    ----------
    move_base_action
        MoveBase action name.
    base_status_topic
        BaseStatus topic name.
    heartbeat_topic
        Heartbeat topic name.
    arm_status_topic
        ArmStatus topic name.
    base_reset_service
        Trigger service that clears the latched watchdog (operator reset, SR-4).
    cmd_vel_topic
        twist_mux input (base.cmd_vel_topic); must not be platform/cmd_vel.
    cmd_frame_id
        header.frame_id of the TwistStamped commands (base.cmd_frame_id).
    odom_topic
        Odometry topic (base.odom_topic).
    estop_topic
        E-stop topic; empty = input not available.
    wifi_topic
        Wi-Fi state topic; empty = not used.
    operator_heartbeat_topic
        Operator heartbeat topic (centaurus.operator_heartbeat_topic); empty = not watched.
    operator_heartbeat_timeout_s
        Maximum operator heartbeat age while driving [s] (task.operator_heartbeat_timeout_s).
    max_linear_speed_mps
        <= 0.1 (SR-3).
    max_angular_speed_radps
        <= 0.1 (proposal).
    position_tolerance_m
        0.10 (FR-4).
    yaw_tolerance_deg
        5.0 (FR-4).
    k_p_linear
        Linear gain [1/s].
    k_theta
        Angular gain [1/s].
    control_rate_hz
        Control and watchdog rate [Hz] (>= MIN_CONTROL_RATE_HZ = 20: the wheel controller's
        reference_timeout of 0.1 s needs a command at least every 0.05 s with margin).
    heartbeat_timeout_s
        Watchdog heartbeat timeout [s].
    odom_timeout_s
        Watchdog odometry timeout [s].
    arm_status_timeout_s
        Maximum ArmStatus age for the SR-6 interlock [s] (base.arm_status_timeout_s, ADR-008).
    time_limit_factor
        Time-limit factor [-]; the base time limit is computed only in this node.
    time_limit_margin_s
        Time-limit margin [s].
    status_rate_hz
        BaseStatus rate [Hz].

    """

    move_base_action: str
    base_status_topic: str
    heartbeat_topic: str
    arm_status_topic: str
    base_reset_service: str
    cmd_vel_topic: str
    cmd_frame_id: str
    odom_topic: str
    estop_topic: str
    wifi_topic: str
    operator_heartbeat_topic: str
    operator_heartbeat_timeout_s: float
    max_linear_speed_mps: float
    max_angular_speed_radps: float
    position_tolerance_m: float
    yaw_tolerance_deg: float
    k_p_linear: float
    k_theta: float
    control_rate_hz: float
    heartbeat_timeout_s: float
    odom_timeout_s: float
    arm_status_timeout_s: float
    time_limit_factor: float
    time_limit_margin_s: float
    status_rate_hz: float


class _ActiveGoal:
    """Book-keeping of the one active MoveBase goal (guarded by BaseInterfaceNode._lock)."""

    def __init__(self, goal: Pose2D, deadline_s: float, time_limit_s: float) -> None:
        """
        Store the goal and its deadline.

        Parameters
        ----------
        goal
            Base goal in the odometry frame.
        deadline_s
            Monotonic time [s] after which the goal fails (base time limit).
        time_limit_s
            The time limit itself [s], for the reason text.

        """
        self.goal = goal
        self.deadline_s = deadline_s
        self.time_limit_s = time_limit_s
        self.done = threading.Event()
        self.success = False
        self.reason = ''
        self.cancelled = False

    def finish(self, success: bool, reason: str = '') -> None:
        """
        Record the outcome once and wake the execute callback.

        Parameters
        ----------
        success
            True only on arrival within the tolerance (FR-4).
        reason
            Failure reason; empty on success.

        """
        if not self.done.is_set():
            self.success, self.reason = success, reason
            self.done.set()


class BaseInterfaceNode(Node):
    """Node 'base_interface' (see module docstring for all interfaces and QoS)."""

    def __init__(self, pose_source: PoseSource | None = None,
                 motion_backend: MotionBackend | None = None, **node_kwargs) -> None:
        """
        Declare parameters, build config, seams, watchdog and all interfaces.

        Parameters
        ----------
        pose_source
            Seam 1; None = OdometryPoseSource on base.odom_topic.
        motion_backend
            Seam 2; None = CmdVelBackend publishing on base.cmd_vel_topic.
        **node_kwargs
            Passed to rclpy Node (context, parameter_overrides, namespace).

        Raises
        ------
        ValueError
            Invalid configuration, e.g. limits above 0.1 m/s (SR-3) or a cmd_vel topic
            ending in platform/cmd_vel — the node refuses to start.

        """
        super().__init__('base_interface', **node_kwargs)
        self._config = self._load_config()
        c = self._config
        self._limits = VelocityLimits(c.max_linear_speed_mps, c.max_angular_speed_radps)
        checked = check_configured_limits(self._limits)
        if not checked.ok:
            raise ValueError(checked.reason)
        self._lock = threading.RLock()
        self._group = ReentrantCallbackGroup()
        self._active: _ActiveGoal | None = None
        self._arm_status: ArmStatusSample | None = None
        self._estop = False
        self._verdict = WatchdogVerdict(stop=True, reasons=('watchdog not evaluated yet',))
        self._last_command = ZERO_TWIST
        self._zero_until_s = 0.0
        self._last_seq: int | None = None
        self._operator_heartbeat_s: float | None = None
        self._shut_down = False
        self._watchdog = Watchdog(WatchdogConfig(c.heartbeat_timeout_s, c.odom_timeout_s))
        self._cmd_pub = self.create_publisher(TwistStamped, c.cmd_vel_topic, 10)
        self._pose_source = pose_source or OdometryPoseSource(
            self, c.odom_topic, now_s=time.monotonic, callback_group=self._group)
        self._motion_backend = motion_backend or CmdVelBackend(
            self._publish_twist, ControllerGains(c.k_p_linear, c.k_theta), self._limits,
            GoalTolerance(c.position_tolerance_m, c.yaw_tolerance_deg))
        self._create_interfaces()
        self._control_timer = self.create_timer(1.0 / c.control_rate_hz, self._control_step,
                                                callback_group=self._group)
        self._status_timer = self.create_timer(1.0 / c.status_rate_hz, self._publish_status,
                                               callback_group=self._group)
        self.get_logger().info(
            f'base_interface ready: cmd_vel {c.cmd_vel_topic} at {c.control_rate_hz} Hz, '
            f'limits {c.max_linear_speed_mps} m/s, {c.max_angular_speed_radps} rad/s')

    def _load_config(self) -> BaseConfig:
        """
        Declare and read all parameters and return a validated BaseConfig.

        Returns
        -------
            The BaseConfig.

        Raises
        ------
        ValueError
            Missing/empty required names, cmd_vel_topic ending in 'platform/cmd_vel',
            limits above the hard limits, control_rate_hz < MIN_CONTROL_RATE_HZ.

        """
        descriptor = ParameterDescriptor(dynamic_typing=True)
        values = {}
        problems = []
        for field in fields(BaseConfig):
            name = f"{SECTION.get(field.name, 'base')}.{field.name}"
            value = self.declare_parameter(name, None, descriptor).value
            if field.name in NAME_FIELDS + OPTIONAL_NAME_FIELDS:
                if not isinstance(value, str):
                    problems.append(f'{name} is missing or not a string (TODO VERIFY)')
                elif field.name in NAME_FIELDS and not value.strip():
                    problems.append(f'{name} is empty (TODO VERIFY)')
            elif (isinstance(value, bool) or not isinstance(value, (int, float))
                  or not math.isfinite(value)):
                problems.append(f'{name} = {value!r} is missing or not a number')
            elif value <= 0.0:
                problems.append(f'{name} = {value} must be > 0')
            values[field.name] = float(value) if isinstance(value, int) and not isinstance(
                value, bool) else value
        if not problems:
            topic = values['cmd_vel_topic'].rstrip('/')
            if topic == 'platform/cmd_vel' or topic.endswith('/platform/cmd_vel'):
                problems.append(f'base.cmd_vel_topic = {topic} is the twist_mux output: it '
                                'bypasses the mux and its stop logic (SR-5)')
            if values['control_rate_hz'] < MIN_CONTROL_RATE_HZ:
                problems.append(f"base.control_rate_hz = {values['control_rate_hz']} < "
                                f'{MIN_CONTROL_RATE_HZ}: the wheel controller drops commands '
                                'older than 0.1 s (reference_timeout)')
        if problems:
            raise ValueError('base_interface refuses to start:\n' + '\n'.join(problems))
        return BaseConfig(**values)

    def _create_interfaces(self) -> None:
        """Create the action server, publishers and subscriptions of the module docstring."""
        c = self._config
        self._action_server = ActionServer(
            self, MoveBase, c.move_base_action, execute_callback=self._execute_move_base,
            goal_callback=self._on_move_base_goal, cancel_callback=self._on_move_base_cancel,
            callback_group=self._group)
        self._status_pub = self.create_publisher(BaseStatus, c.base_status_topic, 10)
        self.create_service(Trigger, c.base_reset_service, self._on_reset_watchdog,
                            callback_group=self._group)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Heartbeat, c.heartbeat_topic, self._on_heartbeat, best_effort,
                                 callback_group=self._group)
        self.create_subscription(ArmStatus, c.arm_status_topic, self._on_arm_status, 10,
                                 callback_group=self._group)
        if c.operator_heartbeat_topic:
            self.create_subscription(Heartbeat, c.operator_heartbeat_topic,
                                     self._on_operator_heartbeat, best_effort,
                                     callback_group=self._group)
        if c.estop_topic:
            self.create_subscription(Bool, c.estop_topic, self._on_estop, best_effort,
                                     callback_group=self._group)
        if c.wifi_topic:
            self.create_subscription(Bool, c.wifi_topic, self._on_wifi, best_effort,
                                     callback_group=self._group)

    def _on_reset_watchdog(self, request: Trigger.Request,
                           response: Trigger.Response) -> Trigger.Response:
        """
        Clear the latched watchdog if all inputs are fresh and safe and no goal is active.

        Parameters
        ----------
        request
            Incoming service request.
        response
            Response object to fill and return.

        Returns
        -------
        Trigger.Response
            success True with 'base watchdog cleared' (or 'not tripped'), else success False
            with the reason (an active goal, or the stale / unsafe inputs).

        """
        with self._lock:
            now_s = time.monotonic()
            if self._active is not None:
                response.success = False
                response.message = 'base watchdog reset refused: a MoveBase goal is active'
                return response
            sample = self._pose_source.latest()
            if sample is not None:
                self._watchdog.feed_odometry(sample.stamp_s)
            if not self._watchdog.latched:
                response.success, response.message = True, 'base watchdog not tripped'
            elif self._watchdog.reset(now_s):
                response.success, response.message = True, 'base watchdog cleared'
            else:
                response.success = False
                response.message = ('base watchdog reset refused: '
                                    + ', '.join(self._watchdog.current_reasons(now_s)))
            self._verdict = self._watchdog.evaluate(now_s)
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warning(response.message)
        return response

    def _on_move_base_goal(self, goal: MoveBase.Goal) -> GoalResponse:
        """
        Accept a goal unless another one is active; refusals with reasons go into the result.

        Parameters
        ----------
        goal
            Incoming MoveBase goal.

        Returns
        -------
        GoalResponse
            GoalResponse.ACCEPT, or REJECT while another goal is active.

        """
        with self._lock:
            if self._active is not None and not self._active.done.is_set():
                self.get_logger().warning('MoveBase goal rejected: another goal is active')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_move_base_cancel(self, goal_handle) -> CancelResponse:
        """
        Stop the base at once (zero velocity in this callback, FR-8); accept the cancel.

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
            self._stop_base()
            if self._active is not None:
                self._active.cancelled = True
                self._active.finish(False, 'cancelled')
        return CancelResponse.ACCEPT

    def _execute_move_base(self, goal_handle) -> MoveBase.Result:
        """
        Run one base move until arrival, failure, time limit, watchdog stop or cancel.

        Parameters
        ----------
        goal_handle
            rclpy ServerGoalHandle of the MoveBase goal.

        Returns
        -------
            MoveBase.Result with success only within tolerance (FR-4) and the measured stop pose
            final_x/y/yaw from the PoseSource (FR-7).

        """
        request = goal_handle.request
        grace_until = time.monotonic() + self._input_grace_s()
        while True:  # inputs that are missing or stale may still arrive (start-up race)
            now = time.monotonic()
            with self._lock:
                refusal, permanent = self._refusal(request, now)
            if not refusal or permanent or now >= grace_until or goal_handle.is_cancel_requested:
                break
            time.sleep(INPUT_POLL_S)
        with self._lock:
            if refusal:
                self.get_logger().warning(f'MoveBase refused: {refusal}')
                goal_handle.abort()
                return self._result(False, refusal, None)
            sample = self._pose_source.latest()
            goal = Pose2D(float(request.x), float(request.y), wrap_angle(float(request.yaw)))
            distance, _ = goal_error(sample.pose, goal)
            angle = wrap_angle(goal.yaw - sample.pose.yaw)
            limit_s = base_time_limit_s(distance, angle, self._limits,
                                        self._config.time_limit_factor,
                                        self._config.time_limit_margin_s)
            active = _ActiveGoal(goal, now + limit_s, limit_s)
            self._active = active
            self._motion_backend.start(goal)
        self.get_logger().info(f'MoveBase to ({goal.x:.3f}, {goal.y:.3f}, {goal.yaw:.3f}) in '
                               f'{sample.frame_id}, time limit {limit_s:.1f} s')
        while not active.done.wait(FEEDBACK_PERIOD_S):
            if goal_handle.is_cancel_requested:
                self._on_move_base_cancel(goal_handle)
                break
            latest = self._pose_source.latest()
            if latest is not None:
                d, h = goal_error(latest.pose, goal)
                goal_handle.publish_feedback(MoveBase.Feedback(remaining_distance_m=d,
                                                               remaining_angle_deg=h))
        with self._lock:
            if self._active is active:
                self._active = None
        result = self._result(active.success, active.reason, goal)
        if active.cancelled or goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif active.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f'MoveBase finished: success={result.success} {result.reason} '
                               f'error {result.error_m:.3f} m / {result.error_deg:.1f} deg')
        return result

    def _input_grace_s(self) -> float:
        """Return how long a new goal may wait for missing or stale inputs [s]."""
        c = self._config
        return max(c.heartbeat_timeout_s, c.odom_timeout_s, c.arm_status_timeout_s,
                   c.operator_heartbeat_timeout_s if c.operator_heartbeat_topic else 0.0)

    def _operator_link(self, now_s: float):
        """
        Return the operator link check (SR-5); always Ok() when no topic is configured.

        Parameters
        ----------
        now_s
            Current monotonic time [s].

        Returns
        -------
            core.result Ok() or Refused(reason naming SR-5).

        """
        if not self._config.operator_heartbeat_topic:
            return check_operator_link(now_s, now_s, self._config.operator_heartbeat_timeout_s)
        return check_operator_link(self._operator_heartbeat_s, now_s,
                                   self._config.operator_heartbeat_timeout_s)

    def _refusal(self, request: MoveBase.Goal, now_s: float) -> tuple[str, bool]:
        """
        Return why a new goal must be refused; resets the watchdog latch when all is fresh.

        Parameters
        ----------
        request
            The MoveBase goal.
        now_s
            Current monotonic time [s].

        Returns
        -------
        tuple[str, bool]
            (reason, permanent): reason '' = accept; permanent = waiting cannot help (frame,
            non-finite goal), otherwise the input may still arrive within _input_grace_s.

        """
        if not all(math.isfinite(v) for v in (request.x, request.y, request.yaw)):
            return 'goal contains a non-finite value', True
        sample = self._pose_source.latest()
        if sample is None:
            return 'no base pose yet (odometry not received)', False
        if request.frame_id != sample.frame_id:
            return (f"goal frame '{request.frame_id}' is not the odometry frame "
                    f"'{sample.frame_id}' (ADR-007)"), True
        interlock = check_arm_interlock(self._arm_status, now_s,
                                        self._config.arm_status_timeout_s)
        if not interlock.ok:
            return interlock.reason, False
        operator = self._operator_link(now_s)
        if not operator.ok:
            return operator.reason, False
        self._watchdog.feed_odometry(sample.stamp_s)
        if not self._watchdog.reset(now_s):
            verdict = self._watchdog.evaluate(now_s)
            return 'watchdog: ' + ', '.join(verdict.reasons), False
        self._verdict = self._watchdog.evaluate(now_s)
        return '', False

    def _result(self, success: bool, reason: str, goal: Pose2D | None) -> MoveBase.Result:
        """Build a MoveBase result with the MEASURED pose (FR-4, FR-7)."""
        result = MoveBase.Result(success=success, reason=reason)
        sample = self._pose_source.latest()
        if sample is not None:
            result.final_x, result.final_y = sample.pose.x, sample.pose.y
            result.final_yaw = wrap_angle(sample.pose.yaw)
            if goal is not None:
                result.error_m, result.error_deg = goal_error(sample.pose, goal)
            else:
                result.error_m = result.error_deg = math.nan
        else:
            result.final_x = result.final_y = result.final_yaw = math.nan
            result.error_m = result.error_deg = math.nan
        return result

    def _control_step(self) -> None:
        """Run one control cycle: watchdog first, then the backend update."""
        now = time.monotonic()
        with self._lock:
            if self._shut_down:
                return
            sample = self._pose_source.latest()
            if sample is not None:
                self._watchdog.feed_odometry(sample.stamp_s)
            self._verdict = self._watchdog.evaluate(now)
            active = self._active if (self._active and not self._active.done.is_set()) else None
            if active is None:
                if now < self._zero_until_s:
                    self._publish_twist(ZERO_TWIST)
                return
            if self._verdict.stop:
                self._stop_base()
                active.finish(False, 'watchdog: ' + ', '.join(self._verdict.reasons))
                return
            interlock = check_arm_interlock(self._arm_status, now,
                                            self._config.arm_status_timeout_s)
            if not interlock.ok:
                self._stop_base()
                active.finish(False, interlock.reason)
                return
            operator = self._operator_link(now)
            if not operator.ok:
                self._stop_base()
                active.finish(False, operator.reason)
                return
            if now > active.deadline_s:
                self._stop_base()
                active.finish(False, f'time limit {active.time_limit_s:.1f} s exceeded')
                return
            update = self._motion_backend.update(sample, now)
            if update.status == BackendStatus.ARRIVED:
                self._stop_base()
                active.finish(True)
            elif update.status in (BackendStatus.FAILED, BackendStatus.IDLE):
                self._stop_base()
                active.finish(False, update.reason or 'motion backend stopped without a result')

    def _stop_base(self) -> None:
        """Stop now: zero velocity in this call, then a STOP_HOLD_S burst of zeros (ADR-012)."""
        self._motion_backend.stop()
        self._publish_twist(ZERO_TWIST)
        self._zero_until_s = time.monotonic() + STOP_HOLD_S

    def _publish_twist(self, command: Twist2D) -> None:
        """
        Publish one Twist2D as TwistStamped (header.frame_id = cmd_frame_id) on cmd_vel.

        Parameters
        ----------
        command
            Body-frame Twist2D to publish [m/s, rad/s].

        """
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._config.cmd_frame_id
        msg.twist.linear.x = float(command.vx)
        msg.twist.linear.y = float(command.vy)
        msg.twist.angular.z = float(command.wz)
        self._last_command = command
        self._cmd_pub.publish(msg)

    def _on_heartbeat(self, msg: Heartbeat) -> None:
        """
        Feed the watchdog with the ARRIVAL time of the heartbeat (clocks may differ).

        Parameters
        ----------
        msg
            Received message.

        """
        with self._lock:
            self._watchdog.feed_heartbeat(time.monotonic())
            if self._last_seq is not None and msg.seq > self._last_seq + 1:
                self.get_logger().warning(f'heartbeat gap: seq {self._last_seq} -> {msg.seq}')
            self._last_seq = msg.seq

    def _on_operator_heartbeat(self, msg: Heartbeat) -> None:
        """
        Store the ARRIVAL time of the operator heartbeat (SR-5; clocks may differ).

        Parameters
        ----------
        msg
            Received message (only its arrival counts).

        """
        with self._lock:
            self._operator_heartbeat_s = time.monotonic()

    def _on_arm_status(self, msg: ArmStatus) -> None:
        """
        Store the latest ArmStatus with its receive time (SR-6 interlock).

        Parameters
        ----------
        msg
            Received message.

        """
        with self._lock:
            self._arm_status = ArmStatusSample(bool(msg.in_transport_posture), time.monotonic())

    def _on_estop(self, msg: Bool) -> None:
        """
        Forward the e-stop state to the watchdog (true = stop).

        Parameters
        ----------
        msg
            Received message.

        """
        with self._lock:
            self._estop = bool(msg.data)
            self._watchdog.set_estop(self._estop)
            if self._estop:
                self._verdict = self._watchdog.evaluate(time.monotonic())
                if self._active is not None and not self._active.done.is_set():
                    self._stop_base()
                    self._active.finish(False, 'watchdog: e-stop active')

    def _on_wifi(self, msg: Bool) -> None:
        """
        Forward the Wi-Fi state to the watchdog (false = link lost).

        Parameters
        ----------
        msg
            Received message.

        """
        with self._lock:
            self._watchdog.set_link(bool(msg.data))

    def _publish_status(self) -> None:
        """Publish BaseStatus (pose, moving, estop, watchdog_tripped)."""
        with self._lock:
            sample = self._pose_source.latest()
            msg = BaseStatus()
            msg.moving = (self._active is not None and not self._active.done.is_set()
                          and not self._last_command.is_zero())
            msg.estop = self._estop
            msg.watchdog_tripped = self._verdict.stop
        if sample is not None:
            msg.header.frame_id = sample.frame_id
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.x, msg.y, msg.yaw = sample.pose.x, sample.pose.y, wrap_angle(sample.pose.yaw)
        else:
            msg.x = msg.y = msg.yaw = math.nan
        self._status_pub.publish(msg)

    def latest_pose(self) -> Pose2D | None:
        """
        Return the latest measured pose (for tests and logging), or None.

        Returns
        -------
        Pose2D | None
            Latest measured Pose2D, or None if no odometry arrived yet.

        """
        sample = self._pose_source.latest()
        return sample.pose if sample is not None else None

    def destroy_node(self) -> None:
        """Publish zero velocity before the node goes away (shutdown is a stop, SR-5)."""
        with self._lock:
            if not self._shut_down:
                self._shut_down = True
                self._motion_backend.stop()
                if self._active is not None:
                    self._active.finish(False, 'base_interface shut down')
                for _ in range(3):
                    try:
                        self._publish_twist(ZERO_TWIST)
                    except Exception:  # noqa: B902 - context may already be shut down
                        break
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    """
    Start base_interface with a MultiThreadedExecutor (console script 'base_interface').

    Parameters
    ----------
    args
        Command-line arguments passed to rclpy.init (None = sys.argv).

    """
    rclpy.init(args=args)
    node = BaseInterfaceNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
