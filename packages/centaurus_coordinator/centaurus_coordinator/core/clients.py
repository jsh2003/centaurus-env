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
Seams to the motion layers: abstract ArmClient / BaseClient used by the task runner (SD5.5).

Owner role: coordinator (Hof).

What it does:
    Defines what the coordinator needs from arm_interface and base_interface, as non-blocking
    "start a step, poll it, cancel it" operations. The ROS implementations (RosArmClient,
    RosBaseClient in task_server_node.py) wrap the MoveArm / MoveBase actions and the
    ComputeArmGoal service; the L1 doubles (StubArmClient / StubBaseClient in test/doubles.py)
    script success, failure and hanging, so the whole task sequence is unit-testable without ROS.

Called by: centaurus_coordinator.core.task_runner (constructor injection).
Calls: nothing (interfaces only, plus data types).

Frames and units: base goals, stop poses and snapshots in the ODOMETRY frame of base_interface
    (BaseSnapshot.frame_id; the task runner converts to and from the task frame, ADR-007); arm
    targets in the ARM BASE frame; metres, radians, seconds.

Deliberately NOT done here: no ROS, no retries (FAILED never retries, CLAUDE.md §5).
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from typing import Any

from centaurus_coordinator.core.result import Result
from centaurus_coordinator.core.task_frame import Pose2D


class StepStatus(Enum):
    """State of one started step."""

    PENDING = 'PENDING'
    SUCCEEDED = 'SUCCEEDED'
    FAILED = 'FAILED'


@dataclass(frozen=True)
class StepResult:
    """
    Poll result of a step.

    Attributes
    ----------
    status
        PENDING, SUCCEEDED or FAILED.
    reason
        Failure/refusal reason from the motion layer; empty otherwise.
    payload
        Step-specific data: measured stop Pose2D (base move), joint tuple (IK), achieved
        EndEffectorPose or None (arm move; None = arm_interface reported no pose).

    """

    status: StepStatus
    reason: str = ''
    payload: Any = None


@dataclass(frozen=True)
class EndEffectorPose:
    """
    Achieved end-effector pose reported with a successful MoveArm (forward kinematics).

    Attributes
    ----------
    position_m
        Position (x, y, z) [m] of arm.tip_link in the ARM BASE frame.
    tool_axis
        Tool axis (local +z of the tip), unit vector, arm base frame.

    """

    position_m: tuple[float, float, float]
    tool_axis: tuple[float, float, float]


class StepHandle(ABC):
    """A started arm/base step."""

    @abstractmethod
    def poll(self) -> StepResult:
        """
        Return the current StepResult without blocking.

        Returns
        -------
        StepResult
            Current StepResult (PENDING, SUCCEEDED or FAILED).

        """

    @abstractmethod
    def cancel(self) -> None:
        """Request cancellation (must reach the motion layer within the 1 s budget, FR-8)."""


@dataclass(frozen=True)
class ArmSnapshot:
    """
    Latest ArmStatus as seen by the coordinator.

    Attributes
    ----------
    in_transport_posture
        ArmStatus.in_transport_posture.
    moving
        ArmStatus.moving.
    age_s
        Time since it arrived [s]; inf if never received.

    """

    in_transport_posture: bool
    moving: bool
    age_s: float


@dataclass(frozen=True)
class BaseSnapshot:
    """
    Latest BaseStatus as seen by the coordinator.

    Attributes
    ----------
    pose_odom
        Base pose in the odometry frame (BaseStatus x, y, yaw).
    frame_id
        Name of that frame (BaseStatus.header.frame_id); empty if no status arrived yet.
        MoveBase goals must be sent in this frame (ADR-007).
    moving
        BaseStatus.moving.
    estop
        BaseStatus.estop.
    watchdog_tripped
        BaseStatus.watchdog_tripped.
    age_s
        Time since it arrived [s]; inf if never received.

    """

    pose_odom: Pose2D
    frame_id: str
    moving: bool
    estop: bool
    watchdog_tripped: bool
    age_s: float


class ArmClient(ABC):
    """What the coordinator needs from arm_interface."""

    @abstractmethod
    def move_named(self, name: str, duration_s: float) -> StepHandle:
        """
        Start a MoveArm goal to a named pose (e.g. 'transport').

        Parameters
        ----------
        name
            Named pose from named_poses.yaml, e.g. 'transport'.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step; payload on success = EndEffectorPose or None.

        """

    @abstractmethod
    def move_joints(self, joints: tuple[float, ...], duration_s: float) -> StepHandle:
        """
        Start a MoveArm goal to 7 joint angles [rad].

        Parameters
        ----------
        joints
            7 joint angles [rad], joint order joint_1 .. joint_7.
        duration_s
            Movement duration [s]; must be >= arm.min_move_duration_s (8 s, SR-3).

        Returns
        -------
        StepHandle
            Handle of the started MoveArm step; payload on success = EndEffectorPose or None.

        """

    @abstractmethod
    def compute_arm_goal(self, position_m: tuple[float, float, float],
                         tool_axis: tuple[float, float, float]) -> StepHandle:
        """
        Start a ComputeArmGoal request (arm base frame); payload = joint tuple on success.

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

    @abstractmethod
    def snapshot(self) -> ArmSnapshot:
        """
        Return the latest ArmStatus snapshot.

        Returns
        -------
        ArmSnapshot
            Latest status snapshot including its age [s].

        """


class BaseClient(ABC):
    """What the coordinator needs from base_interface."""

    @abstractmethod
    def move_to(self, goal: Pose2D, frame_id: str) -> StepHandle:
        """
        Start a MoveBase goal (odometry frame); payload = measured stop Pose2D on completion.

        Parameters
        ----------
        goal
            Base goal in the odometry frame [m, rad] (task_frame.task_to_odom of the base goal).
        frame_id
            Frame of the goal; must be BaseSnapshot.frame_id (base_interface refuses others).

        Returns
        -------
        StepHandle
            Handle of the started MoveBase step; payload = measured stop Pose2D in the same
            (odometry) frame. A failure reason of base_interface (e.g. its time limit) is
            passed on unchanged in StepResult.reason.

        """

    @abstractmethod
    def snapshot(self) -> BaseSnapshot:
        """
        Return the latest BaseStatus snapshot.

        Returns
        -------
        BaseSnapshot
            Latest status snapshot including its age [s].

        """

    @abstractmethod
    def reset_watchdog(self) -> Result:
        """
        Ask base_interface to clear its latched watchdog (operator reset, SR-4 / SR-5).

        Returns
        -------
        Result
            Ok() once the latch is cleared; Refused(reason) if an input is still stale or
            unsafe (e.g. e-stop active), a MoveBase goal is active, or base_interface does not
            answer.

        """
