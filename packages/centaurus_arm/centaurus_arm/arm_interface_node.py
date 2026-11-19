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

Parameters read: arm.* and centaurus.* from common.yaml, <target>.yaml, named_poses.yaml.

Deliberately NOT done here: no task sequencing (task_server), no frame transformation from the task
    frame (task_server sends targets already in arm.base_frame), no base commands, and no
    trajectories from MoveIt plans (the retired eps_mirror path).

Units and frames: joint angles [rad], durations [s]; ComputeArmGoal targets in arm.base_frame [m].
"""

from dataclasses import dataclass

from centaurus_arm.core.ik_backend import IkBackend
from centaurus_arm.core.result import Result
from centaurus_interfaces.action import MoveArm
from centaurus_interfaces.srv import ComputeArmGoal
import rclpy
from rclpy.action import CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState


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

    """

    move_arm_action: str
    compute_arm_goal_service: str
    arm_status_topic: str
    trajectory_action: str
    joint_states_topic: str
    joint_names: tuple[str, ...]
    min_move_duration_s: float
    transport_tolerance_rad: float
    status_rate_hz: float
    named_poses_verified: bool
    joint_state_timeout_s: float
    half_turn_margin_rad: float
    robot_description_topic: str
    soft_joint_lower_deg: tuple[float, ...]
    soft_joint_upper_deg: tuple[float, ...]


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
        self._ik_backend = ik_backend
        # TODO(SD5.2): 1. self._config = self._load_config(); named poses via
        #              core.named_poses.load_named_poses
        # TODO(SD5.2): 2. if ik_backend is None create it from arm.ik_backend: 'moveit' ->
        #              MoveItIkBackend(self, arm.ik_service, arm.moveit_group, arm.tip_link,
        #              arm.base_frame, joint_names, arm.ik_roll_samples, arm.ik_timeout_s,
        #              fk_service_name=arm.fk_service); refuse the start if arm.ik_service is ''
        #              (TODO VERIFY); an empty arm.fk_service only disables the reported pose
        # TODO(SD5.2): 3. self._create_interfaces() (action server, service, publisher,
        #              subscription, controller action client) with a ReentrantCallbackGroup
        # TODO(SD5.2): 4. start the ArmStatus timer at status_rate_hz
        self._config = self._load_config()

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
        # TODO(SD5.2): 1. declare every parameter listed in ArmConfig (no defaults for names: an
        #              empty name means TODO VERIFY and must stop the start-up). Exception:
        #              arm.joint_prefix may be '' (real Kortex arm); refuse the start unless
        #              arm.joint_prefix_verified is true (config_schema.VERIFIED_BY_FLAG)
        # TODO(SD5.2): 2. joint_names = [f'{prefix}joint_{i}' for i in 1..7]
        # TODO(SD5.2): 3. raise ValueError naming the parameter if a check fails
        raise NotImplementedError('SD5.2: ArmInterfaceNode._load_config')

    def _create_interfaces(self) -> None:
        """Create the action server, service server, publisher, subscription and action client."""
        # TODO(SD5.2): 1. ActionServer(MoveArm, goal_callback=_on_move_arm_goal,
        #              cancel_callback=_on_move_arm_cancel, execute_callback=_execute_move_arm)
        # TODO(SD5.2): 2. create_service(ComputeArmGoal, ..., _on_compute_arm_goal)
        # TODO(SD5.2): 3. ArmStatus publisher (reliable, depth 10), JointState subscription,
        #              robot description subscription (reliable, TRANSIENT_LOCAL, depth 1) ->
        #              core.urdf_limits.joint_limits_from_urdf(msg.data, joint_names); refuse
        #              unless core.limits.check_soft_inside_description(software limits,
        #              description limits); store both, ik_backend.set_joint_limits(software
        #              limits); refuse every MoveArm / ComputeArmGoal until then
        # TODO(SD5.2): 4. ActionClient(FollowJointTrajectory, trajectory_action)
        raise NotImplementedError('SD5.2: ArmInterfaceNode._create_interfaces')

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
        # TODO(SD5.2): 1. REJECT if a goal is active (log why)
        # TODO(SD5.2): 2. ACCEPT otherwise — refusals go into Result.reason so the caller sees why
        raise NotImplementedError('SD5.2: ArmInterfaceNode._on_move_arm_goal')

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
        # TODO(SD5.2): 1. cancel the active FollowJointTrajectory goal (cancel_goal_async)
        # TODO(SD5.2): 2. return CancelResponse.ACCEPT
        raise NotImplementedError('SD5.2: ArmInterfaceNode._on_move_arm_cancel')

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
        # TODO(SD5.2): 0. refuse with core.link_check.joint_state_problem(...) if it returns a
        #              reason (no new arm motion over a lost Kinova link, SR-5)
        # TODO(SD5.2): 1. limits.check_move_duration(goal.duration_s, min_move_duration_s) —
        #              Refused -> abort with reason, send NOTHING to the controller (SR-3)
        # TODO(SD5.2): 2. named_pose set -> named_poses.select_pose; else check_joint_count; then
        #              core.limits.check_move_limits(current joints, target, software limits,
        #              description limits): target inside the software limits, start inside
        #              the description limits (a way back inside is allowed, decided 18 Nov)
        # TODO(SD5.2): 2b. continuous joints (ADR-011): mask = joint_path.continuous_mask(limits);
        #              refuse with joint_path.half_turn_problem(current, target, mask,
        #              half_turn_margin_rad); any path check samples joint_path.interpolate(...),
        #              the path the controller really drives. Send exactly ONE trajectory point
        #              (the controller wraps only towards the first point)
        # TODO(SD5.2): 3. result = self._send_trajectory(positions, duration_s)
        # TODO(SD5.2): 4. publish feedback progress = elapsed / duration while waiting
        # TODO(SD5.2): 5. on cancel: canceled(); on controller error: abort() with error_string
        # TODO(SD5.2): 6. on success: ik_backend.end_effector_pose(latest measured joints) ->
        #              result.end_effector_pose (header.frame_id = arm.base_frame, stamp = joint
        #              state time); on Refused log the reason and leave it empty — success is
        #              decided by the controller alone (FR-5)
        raise NotImplementedError('SD5.2: ArmInterfaceNode._execute_move_arm')

    def _send_trajectory(self, positions: tuple[float, ...], duration_s: float) -> Result:
        """
        Send a one-point trajectory to the controller and wait for its result.

        Parameters
        ----------
        positions
            7 joint angles [rad] (already checked).
        duration_s
            time_from_start of the single point [s] (>= 8 s).

        Returns
        -------
            Ok() after error_code == SUCCESSFUL, else Refused(controller error_string).

        """
        # TODO(SD5.2): 1. Refused('arm controller not available') if wait_for_server fails
        # TODO(SD5.2): 2. JointTrajectory(joint_names=config.joint_names, one point with
        #              positions, zero velocities, time_from_start=duration_s)
        # TODO(SD5.2): 3. send_goal_async, wait for acceptance and result (no busy loop on the
        #              executor thread: use a ReentrantCallbackGroup)
        raise NotImplementedError('SD5.2: ArmInterfaceNode._send_trajectory')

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
        # TODO(SD5.2): 0. refuse with core.link_check.joint_state_problem(...) if it returns a
        #              reason (the IK seed would be stale, SR-5)
        # TODO(SD5.2): 1. refuse if request.target.header.frame_id != arm.base_frame
        # TODO(SD5.2): 2. build IkRequest (position, tool axis = quaternion z column, seed =
        #              latest joint state)
        # TODO(SD5.2): 3. call self._ik_backend.solve and copy Ok/Refused into the response
        raise NotImplementedError('SD5.2: ArmInterfaceNode._on_compute_arm_goal')

    def _on_joint_state(self, msg: JointState) -> None:
        """
        Store the latest 7 arm joint angles (ordered by config.joint_names).

        Parameters
        ----------
        msg
            Received message.

        """
        # TODO(SD5.2): 1. the topic is shared with the 4 wheel joints (sim 12 Nov:
        #              /r100_0000/platform/joint_states): build {name: position}, pick the 7
        #              config.joint_names in order, ignore every other joint
        # TODO(SD5.2): 2. skip the message if any arm joint is missing (no partial update)
        # TODO(SD5.2): 3. store positions with the monotonic receive time
        raise NotImplementedError('SD5.2: ArmInterfaceNode._on_joint_state')

    def _publish_status(self) -> None:
        """Publish ArmStatus: in_transport_posture, moving, last_error (SR-6)."""
        # TODO(SD5.2): 1. in_transport_posture = transport_check.is_in_transport_posture(latest
        #              joints, transport pose, tolerance); False if no joint state yet or stale
        # TODO(SD5.2): 2. moving = a MoveArm goal is active; last_error = last refusal reason
        # TODO(SD5.2): 3. Kinova link loss (SR-5, ADR-008): if core.link_check.joint_state_problem(
        #              last complete receive time, now, joint_state_timeout_s) returns a reason,
        #              publish NOTHING (log the reason once); the silence makes task_server STOP
        #              and base_interface stop the base
        raise NotImplementedError('SD5.2: ArmInterfaceNode._publish_status')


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
