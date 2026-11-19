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
Inverse-kinematics seam: abstract IkBackend and the numeric fallback (SD5.2, FR-3, FR-6, FR-7).

Owner role: arm motion layer (Lartey).

What it does:
    Defines the interface every IK implementation must provide, so arm_interface_node can use
    MoveIt (moveit_ik_backend.MoveItIkBackend, collision-aware, FR-6) or the numeric fallback
    (NumericIkBackend, no collision model) without code changes. MoveIt gate passed in the sim on
    17 Nov (docs/2026-11-17_moveit_gate.md): arm.ik_backend = moveit, numeric stays the fallback.

Called by: arm_interface_node (ComputeArmGoal service), tests via FakeIkBackend (test/doubles.py).
Calls: centaurus_arm.core.result, centaurus_arm.core.limits.

Frames and units: IkRequest.position_m and tool_axis are expressed in the ARM BASE frame
    (arm.base_frame); metres; tool_axis is a unit vector. Joint angles in radians, joint_1 ..
    joint_7. Rotation about the tool axis is free (decided 10 Nov), so a solver may choose joint 7.

Deliberately NOT done here: no frame transformation from the task frame (the caller does it with
    the MEASURED base pose, FR-7), no trajectory generation.
"""

from abc import ABC, abstractmethod
from collections.abc import Sequence
from dataclasses import dataclass

from centaurus_arm.core.result import Result


@dataclass(frozen=True)
class IkRequest:
    """
    One IK query in the arm base frame.

    Attributes
    ----------
    position_m
        Target end-effector centre (x, y, z) [m] in the arm base frame.
    tool_axis
        Desired tool axis direction (x, y, z), unit vector, arm base frame.
    seed
        Optional start joint angles [rad] (e.g. current joints); None = solver default.

    """

    position_m: tuple[float, float, float]
    tool_axis: tuple[float, float, float]
    seed: tuple[float, ...] | None = None


class IkBackend(ABC):
    """Interface of every inverse-kinematics implementation (seam, constructor-injected)."""

    @property
    @abstractmethod
    def name(self) -> str:
        """
        Return a short backend name for logs, e.g. 'moveit' or 'numeric'.

        Returns
        -------
        str
            Short backend name used in logs.

        """

    @property
    def joint_limits(self) -> tuple[tuple[float, ...], tuple[float, ...]] | None:
        """
        Return the software joint limits solutions must respect, or None if not set yet.

        Returns
        -------
        tuple[tuple[float, ...], tuple[float, ...]] | None
            (lower, upper) [rad]; continuous joints -inf / +inf.

        """
        return getattr(self, '_joint_limits', None)

    def set_joint_limits(self, lower: Sequence[float], upper: Sequence[float]) -> None:
        """
        Set the software joint limits (description limits minus margin, core.limits.soft_limits).

        arm_interface calls this once the robot description has arrived. A backend then refuses
        or skips solutions outside them instead of returning a goal arm_interface would refuse.

        Parameters
        ----------
        lower
            Lower limits [rad] per joint (continuous: -inf).
        upper
            Upper limits [rad] per joint (continuous: +inf).

        Raises
        ------
        ValueError
            If the lengths differ.

        """
        if len(lower) != len(upper):
            raise ValueError(f'{len(lower)} lower but {len(upper)} upper limits')
        self._joint_limits = (tuple(float(v) for v in lower), tuple(float(v) for v in upper))

    @abstractmethod
    def solve(self, request: IkRequest) -> Result:
        """
        Solve the IK for one request.

        Parameters
        ----------
        request
            Target in the arm base frame.

        Returns
        -------
            Ok(tuple of 7 joint angles [rad] within the joint limits) or Refused(reason), e.g.
            'target 0.95 m from arm base > reach 0.90 m' (FR-3).

        """

    @abstractmethod
    def end_effector_pose(self, joints: Sequence[float]) -> Result:
        """
        Return the pose of the tip link for 7 joint angles (forward kinematics).

        arm_interface reports it in the MoveArm result after the controller confirmed a move, for
        the logged ExecuteTask error estimate (never for acceptance, CLAUDE.md §6).

        Parameters
        ----------
        joints
            7 measured joint angles [rad], joint order joint_1 .. joint_7.

        Returns
        -------
            Ok((position_m, quaternion_xyzw)) in the arm base frame, tool axis = local +z of the
            quaternion; or Refused(reason) if the pose cannot be computed.

        """


class NumericIkBackend(IkBackend):
    """Numeric IK fallback for the Kinova Gen3 7-DOF (no collision model, FR-6 not covered)."""

    def __init__(self, reach_m: float, joint_lower: Sequence[float],
                 joint_upper: Sequence[float], max_iterations: int = 200,
                 tolerance_m: float = 0.001) -> None:
        """
        Store the solver settings.

        Parameters
        ----------
        reach_m
            Maximum reach from the arm base [m] (Gen3: 0.902).
        joint_lower
            Lower joint limits [rad], 7 values.
        joint_upper
            Upper joint limits [rad], 7 values.
        max_iterations
            Iteration limit of the damped least-squares solver.
        tolerance_m
            Position convergence tolerance [m].

        """
        self.reach_m = reach_m
        self.joint_lower = tuple(joint_lower)
        self.joint_upper = tuple(joint_upper)
        self.max_iterations = max_iterations
        self.tolerance_m = tolerance_m

    @property
    def name(self) -> str:
        """
        Return 'numeric'.

        Returns
        -------
        str
            Short backend name used in logs.

        """
        return 'numeric'

    def solve(self, request: IkRequest) -> Result:
        """
        Solve position + tool axis with damped least squares.

        Parameters
        ----------
        request
            Target in the arm base frame.

        Returns
        -------
            Ok(7 joint angles [rad]) or Refused(reason).

        """
        # TODO(SD5.2): 1. refuse if |position_m| > reach_m with both numbers in the reason (FR-3)
        # TODO(SD5.2): 2. refuse if tool_axis is not a unit vector (|norm - 1| > 1e-6)
        # TODO(SD5.2): 3. start at request.seed or the joint-range centre
        # TODO(SD5.2): 4. iterate: error = [target - fk position, axis cross product]; dq = J^T
        #              (J J^T + lambda^2 I)^-1 error (5 constraints, joint 7 free)
        # TODO(SD5.2): 5. stop at |position error| <= tolerance_m and axis error <= 1e-3 rad,
        #              refuse after max_iterations ('IK did not converge')
        # TODO(SD5.2): 6. check limits.check_joint_limits and return its result
        raise NotImplementedError('SD5.2: NumericIkBackend.solve')

    def end_effector_pose(self, joints: Sequence[float]) -> Result:
        """
        Return the tip pose (position, quaternion) from the numeric forward kinematics.

        Parameters
        ----------
        joints
            7 joint angles [rad].

        Returns
        -------
            Ok((position_m, quaternion_xyzw)) in the arm base frame, or Refused(reason).

        """
        # TODO(SD5.2): 1. Refused naming the count if len(joints) != 7
        # TODO(SD5.2): 2. same chain as forward_kinematics; convert the final rotation matrix to a
        #              unit quaternion (x, y, z, w); return Ok((translation, quaternion))
        raise NotImplementedError('SD5.2: NumericIkBackend.end_effector_pose')

    def forward_kinematics(self, joints: Sequence[float]) -> tuple[tuple[float, float, float],
                                                                   tuple[float, float, float]]:
        """
        Return (position [m], tool axis unit vector) of the end effector in the arm base frame.

        Used for the logged end-effector error estimate (ExecuteTask result).

        Parameters
        ----------
        joints
            7 joint angles [rad].

        Returns
        -------
            Tuple (position_m, tool_axis).

        Raises
        ------
        ValueError
            If len(joints) != 7.

        """
        # TODO(SD5.2): 1. Gen3 7-DOF DH parameters from the Kinova user guide (cite the table)
        # TODO(SD5.2): 2. chain the 7 homogeneous transforms + tool offset (gripper unused)
        # TODO(SD5.2): 3. return translation and the z column of the final rotation
        raise NotImplementedError('SD5.2: NumericIkBackend.forward_kinematics')
