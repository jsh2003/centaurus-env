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
    shutdown (FR-8, SR-5: stop within 1 s). This node may run on the Ridgeback PC so that the stop
    still works when the Wi-Fi to the coordinator is lost.

Called by: task_server (MoveBase, Heartbeat), scenario scripts (MoveBase).
Calls: Ridgeback twist_mux input and odometry (names from the target YAML).

Node interfaces (names are parameters, never hard-coded):
    Action server  centaurus.move_base_action   centaurus_interfaces/action/MoveBase
                   (/centaurus/base/move_base), default action QoS
    Publisher      centaurus.base_status_topic  centaurus_interfaces/msg/BaseStatus
                   (/centaurus/base/status), QoS reliable, depth 10, base.status_rate_hz
    Subscription   centaurus.heartbeat_topic    centaurus_interfaces/msg/Heartbeat
                   (/centaurus/heartbeat), QoS best effort, depth 1
    Subscription   centaurus.arm_status_topic   centaurus_interfaces/msg/ArmStatus
                   (/centaurus/arm/status), QoS reliable, depth 10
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

from dataclasses import dataclass

from centaurus_base.core.geometry import Pose2D
from centaurus_base.motion_backend import MotionBackend
from centaurus_base.pose_source import PoseSource
from centaurus_interfaces.action import MoveBase
from centaurus_interfaces.msg import ArmStatus, Heartbeat
import rclpy
from rclpy.action import CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool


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
        Control and watchdog rate [Hz] (>= 10 so a stop takes < 0.1 s).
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
    cmd_vel_topic: str
    cmd_frame_id: str
    odom_topic: str
    estop_topic: str
    wifi_topic: str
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
        self._pose_source = pose_source
        self._motion_backend = motion_backend
        # TODO(SD5.3): 1. self._config = self._load_config(); limits.check_configured_limits
        # TODO(SD5.3): 2. create default seams if None (OdometryPoseSource, CmdVelBackend with
        #              self._publish_twist)
        # TODO(SD5.3): 3. watchdog = core.watchdog.Watchdog(WatchdogConfig(...))
        # TODO(SD5.3): 4. self._create_interfaces(); control timer at control_rate_hz ->
        #              self._control_step; status timer -> self._publish_status
        # TODO(SD5.3): 5. on shutdown (destroy_node) publish zero velocity once more
        self._config = self._load_config()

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
            limits above the hard limits, control_rate_hz < 10.

        """
        # TODO(SD5.3): 1. declare every BaseConfig field (estop/wifi topics may be empty)
        # TODO(SD5.3): 2. raise ValueError naming the parameter on every failed check
        raise NotImplementedError('SD5.3: BaseInterfaceNode._load_config')

    def _create_interfaces(self) -> None:
        """Create the action server, publishers and subscriptions of the module docstring."""
        # TODO(SD5.3): 1. ActionServer(MoveBase, goal/cancel/execute callbacks, Reentrant group)
        # TODO(SD5.3): 2. BaseStatus + TwistStamped publishers; Heartbeat, ArmStatus, e-stop and
        #              Wi-Fi subscriptions with the QoS from the docstring
        raise NotImplementedError('SD5.3: BaseInterfaceNode._create_interfaces')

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
        # TODO(SD5.3): 1. REJECT while a goal is active; ACCEPT otherwise
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_move_base_goal')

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
        # TODO(SD5.3): 1. self._motion_backend.stop() — do not wait for the next control cycle
        # TODO(SD5.3): 2. return CancelResponse.ACCEPT
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_move_base_cancel')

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
        # TODO(SD5.3): 1. sample = pose_source.latest(); refuse if there is none ('no base pose
        #              yet') or goal.frame_id != sample.frame_id (reason names both frames,
        #              ADR-007); refuse with the reason of core.arm_interlock.check_arm_interlock(
        #              self._arm_status, now, arm_status_timeout_s) if it is not Ok (missing,
        #              stale = arm link lost, or not in transport posture; SR-6, SR-5)
        # TODO(SD5.3): 2. watchdog.reset(now); refuse if it does not clear (reason from verdict)
        # TODO(SD5.3): 3. time limit = limits.base_time_limit_s(distance, angle, ...) — the only
        #              place where the base time limit is computed
        # TODO(SD5.3): 4. motion_backend.start(goal); wait on an Event set by _control_step;
        #              publish feedback remaining distance / angle
        # TODO(SD5.3): 5. fill the result from the latest pose (goal_check.goal_error)
        raise NotImplementedError('SD5.3: BaseInterfaceNode._execute_move_base')

    def _control_step(self) -> None:
        """Run one control cycle: watchdog first, then the backend update."""
        # TODO(SD5.3): 1. feed watchdog with the PoseSource stamp; verdict = evaluate(now)
        # TODO(SD5.3): 2. verdict.stop -> motion_backend.stop(), abort the active goal with
        #              ', '.join(verdict.reasons)
        # TODO(SD5.3): 3. check_arm_interlock(...) not Ok while moving -> motion_backend.stop()
        #              in this cycle and abort with its reason (SR-6; stale = Kinova link, SR-5)
        # TODO(SD5.3): 4. else update = motion_backend.update(latest pose, now); ARRIVED/FAILED
        #              -> finish the goal; time limit exceeded -> stop + abort with
        #              'time limit <t> s exceeded'
        raise NotImplementedError('SD5.3: BaseInterfaceNode._control_step')

    def _publish_twist(self, command) -> None:
        """
        Publish one Twist2D as TwistStamped (header.frame_id = cmd_frame_id) on cmd_vel.

        Parameters
        ----------
        command
            Body-frame Twist2D to publish [m/s, rad/s].

        """
        # TODO(SD5.3): 1. msg.twist.linear.x = vx, linear.y = vy, angular.z = wz; stamp = now
        raise NotImplementedError('SD5.3: BaseInterfaceNode._publish_twist')

    def _on_heartbeat(self, msg: Heartbeat) -> None:
        """
        Feed the watchdog with the ARRIVAL time of the heartbeat (clocks may differ).

        Parameters
        ----------
        msg
            Received message.

        """
        # TODO(SD5.3): 1. watchdog.feed_heartbeat(monotonic now); track seq gaps for the log
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_heartbeat')

    def _on_arm_status(self, msg: ArmStatus) -> None:
        """
        Store the latest ArmStatus with its receive time (SR-6 interlock).

        Parameters
        ----------
        msg
            Received message.

        """
        # TODO(SD5.3): 1. self._arm_status = core.arm_interlock.ArmStatusSample(
        #              msg.in_transport_posture, monotonic now); the age check happens in
        #              check_arm_interlock (base.arm_status_timeout_s, ADR-008)
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_arm_status')

    def _on_estop(self, msg: Bool) -> None:
        """
        Forward the e-stop state to the watchdog (true = stop).

        Parameters
        ----------
        msg
            Received message.

        """
        # TODO(SD5.3): 1. watchdog.set_estop(msg.data); stop in the same callback if true
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_estop')

    def _on_wifi(self, msg: Bool) -> None:
        """
        Forward the Wi-Fi state to the watchdog (false = link lost).

        Parameters
        ----------
        msg
            Received message.

        """
        # TODO(SD5.3): 1. watchdog.set_link(msg.data)
        raise NotImplementedError('SD5.3: BaseInterfaceNode._on_wifi')

    def _publish_status(self) -> None:
        """Publish BaseStatus (pose, moving, estop, watchdog_tripped)."""
        # TODO(SD5.3): 1. fill from PoseSource.latest(), backend state and the last verdict;
        #              header.frame_id = sample.frame_id (task_server sends goals in it)
        raise NotImplementedError('SD5.3: BaseInterfaceNode._publish_status')

    def latest_pose(self) -> Pose2D | None:
        """
        Return the latest measured pose (for tests and logging), or None.

        Returns
        -------
        Pose2D | None
            Latest measured Pose2D, or None if no odometry arrived yet.

        """
        # TODO(SD5.3): 1. sample = self._pose_source.latest(); return sample.pose if sample
        raise NotImplementedError('SD5.3: BaseInterfaceNode.latest_pose')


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
