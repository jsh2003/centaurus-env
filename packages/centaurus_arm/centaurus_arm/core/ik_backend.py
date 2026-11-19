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
import math

from centaurus_arm.core.joint_path import continuous_mask, half_turn_problem
from centaurus_arm.core.kinematics import GEN3_CHAIN, KinematicChain, quaternion_from_matrix
from centaurus_arm.core.limits import check_joint_limits
from centaurus_arm.core.result import Ok, Refused, Result
import numpy as np

OUTSIDE_LIMITS = 'solution outside the software joint limits'
HALF_TURN = 'solution needs a near half turn of a continuous joint (ADR-011)'
AXIS_TOLERANCE_RAD = 1e-3  # tool-axis convergence tolerance of the numeric IK [rad]
ROTATION_WEIGHT_M = 0.2    # weight of the axis error against the position error [m/rad]
DAMPING = 0.05             # damping of the least-squares step
MAX_STEP_RAD = 0.2         # largest joint change per iteration [rad]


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
        Set the software joint limits (arm.soft_joint_*_deg, core.limits.soft_limits_from_deg).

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

    def set_half_turn_margin(self, margin_rad: float) -> None:
        """
        Make the backend skip solutions a continuous joint would reach by about half a turn.

        arm_interface refuses such a move (ADR-011, arm.half_turn_margin_rad); a backend that
        knows the margin tries the next candidate instead of returning a goal that is refused
        (soak test 19 Nov: J5 flipped by pi for a reachable target).

        Parameters
        ----------
        margin_rad
            arm.half_turn_margin_rad, in (0, pi).

        Raises
        ------
        ValueError
            If the margin is outside (0, pi).

        """
        if not 0.0 < margin_rad < math.pi:
            raise ValueError(f'half-turn margin must be in (0, pi), got {margin_rad}')
        self._half_turn_margin = float(margin_rad)

    def solution_problem(self, solution: Sequence[float],
                         seed: Sequence[float] | None) -> str | None:
        """
        Return why a solution must be skipped (software limits, half turn from the seed), or None.

        Parameters
        ----------
        solution
            7 joint angles [rad].
        seed
            Current joints [rad] the move starts from, or None.

        Returns
        -------
        str | None
            Reason, or None if the solution is usable.

        """
        limits = self.joint_limits
        if limits is not None and not check_joint_limits(solution, *limits).ok:
            return OUTSIDE_LIMITS
        margin = getattr(self, '_half_turn_margin', None)
        if margin is not None and seed is not None and limits is not None:
            mask = continuous_mask(*limits)
            if half_turn_problem(seed, solution, mask, margin):
                return HALF_TURN
        return None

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


def _near_seed(q: np.ndarray, seed, lower: np.ndarray, upper: np.ndarray) -> tuple[float, ...]:
    """
    Move each continuous joint by whole turns to the equivalent angle nearest the seed (ADR-011).

    Parameters
    ----------
    q
        Solution [rad].
    seed
        Seed joints [rad] or None (then continuous joints are wrapped to (-pi, pi]).
    lower
        Lower limits [rad] (-inf = continuous).
    upper
        Upper limits [rad] (+inf = continuous).

    Returns
    -------
    tuple[float, ...]
        Equivalent solution.

    """
    out = []
    for i, angle in enumerate(q):
        if math.isinf(lower[i]) and math.isinf(upper[i]):
            reference = float(seed[i]) if seed is not None and len(seed) == 7 else 0.0
            angle = reference + math.remainder(float(angle) - reference, 2.0 * math.pi)
        out.append(float(angle))
    return tuple(out)


class NumericIkBackend(IkBackend):
    """Numeric IK fallback for the Kinova Gen3 7-DOF (no collision model, FR-6 not covered)."""

    def __init__(self, reach_m: float, joint_lower: Sequence[float],
                 joint_upper: Sequence[float], max_iterations: int = 200,
                 tolerance_m: float = 0.001, chain: KinematicChain | None = None,
                 restarts: int = 12) -> None:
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
        chain
            Kinematic chain arm base -> tip; None = GEN3_CHAIN (kortex_description values).
            arm_interface replaces it with the chain of the robot description (set_chain).
        restarts
            Additional start points (deterministic) tried when the seed does not converge.

        """
        self.chain = chain if chain is not None else GEN3_CHAIN
        self.restarts = restarts
        self.reach_m = reach_m
        self.joint_lower = tuple(joint_lower)
        self.joint_upper = tuple(joint_upper)
        self.max_iterations = max_iterations
        self.tolerance_m = tolerance_m

    def set_chain(self, chain: KinematicChain) -> None:
        """
        Use the chain of the robot description the arm runs with.

        Parameters
        ----------
        chain
            Chain arm base -> tip with 7 moving joints.

        Raises
        ------
        ValueError
            If the chain does not have 7 moving joints.

        """
        if len(chain.joint_names) != 7:
            raise ValueError(f'expected a 7-joint chain, got {len(chain.joint_names)} joints')
        self.chain = chain

    def _limits(self) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """
        Return the software limits if set, else the constructor limits.

        Returns
        -------
        tuple[tuple[float, ...], tuple[float, ...]]
            (lower, upper) [rad].

        """
        return self.joint_limits or (self.joint_lower, self.joint_upper)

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
        target = np.array(request.position_m, dtype=float)
        distance = float(np.linalg.norm(target))
        if not math.isfinite(distance):
            return Refused('target position is not finite (FR-3)')
        if distance > self.reach_m:
            return Refused(f'target {distance:.2f} m from arm base > reach {self.reach_m:.2f} m '
                           '(FR-3)')
        axis = np.array(request.tool_axis, dtype=float)
        if not abs(float(np.linalg.norm(axis)) - 1.0) <= 1e-6:
            return Refused(f'tool axis {tuple(request.tool_axis)} is not a unit vector (FR-3)')
        lower, upper = (np.array(v, dtype=float) for v in self._limits())
        best = None
        skipped = ''
        for start in self._start_points(request.seed, lower, upper):
            q, pos_err, axis_err = self._iterate(start, target, axis, lower, upper)
            if pos_err <= self.tolerance_m and axis_err <= AXIS_TOLERANCE_RAD:
                q = _near_seed(q, request.seed, lower, upper)
                problem = (None if check_joint_limits(q, lower, upper).ok else OUTSIDE_LIMITS)
                problem = problem or self.solution_problem(q, request.seed)
                if problem is None:
                    return Ok(q)
                skipped = problem  # try the next start point
                continue
            if best is None or pos_err < best:
                best = pos_err
        if skipped:
            return Refused(f'IK: every converged solution skipped: {skipped} (FR-3)')
        return Refused(f'IK did not converge (best position error {best:.3f} m) (FR-3)')

    def _start_points(self, seed, lower: np.ndarray, upper: np.ndarray):
        """
        Yield the seed (if any), the range centre, then deterministic random starts.

        Parameters
        ----------
        seed
            Seed joints [rad] or None.
        lower
            Lower limits [rad].
        upper
            Upper limits [rad].

        Yields
        ------
        np.ndarray
            Start joint vector inside the limits.

        """
        finite = np.isfinite(lower) & np.isfinite(upper)
        centre = np.zeros(len(lower))
        centre[finite] = (lower[finite] + upper[finite]) / 2.0
        if seed is not None and len(seed) == 7:
            yield np.clip(np.array(seed, dtype=float), lower, upper)
        yield centre
        rng = np.random.default_rng(0)
        span_lo = np.where(np.isfinite(lower), lower, -math.pi)
        span_hi = np.where(np.isfinite(upper), upper, math.pi)
        for _ in range(self.restarts):
            yield rng.uniform(span_lo, span_hi)

    def _iterate(self, q: np.ndarray, target: np.ndarray, axis: np.ndarray,
                 lower: np.ndarray, upper: np.ndarray) -> tuple[np.ndarray, float, float]:
        """
        Run damped least squares from q; return (q, position error [m], axis error [rad]).

        Error vector: position difference and z_tip x z_target (5 constraints, joint 7 free).
        Limited joints are projected back into their range after every step.

        Parameters
        ----------
        q
            Start joints [rad].
        target
            Target position [m] in the arm base frame.
        axis
            Target tool axis (unit vector).
        lower
            Lower limits [rad].
        upper
            Upper limits [rad].

        Returns
        -------
        tuple[np.ndarray, float, float]
            Final joints, position error [m], axis error [rad].

        """
        q = q.copy()
        pos_err = axis_err = math.inf
        for _ in range(self.max_iterations):
            pose, jac = self.chain.jacobian(q)
            dp = target - pose[:3, 3]
            z = pose[:3, 2]
            dw = np.cross(z, axis)
            pos_err = float(np.linalg.norm(dp))
            axis_err = math.atan2(float(np.linalg.norm(dw)), float(np.dot(z, axis)))
            if pos_err <= self.tolerance_m and axis_err <= AXIS_TOLERANCE_RAD:
                break
            error = np.concatenate((dp, ROTATION_WEIGHT_M * dw))
            j = jac.copy()
            j[3:, :] *= ROTATION_WEIGHT_M
            dq = j.T @ np.linalg.solve(j @ j.T + DAMPING ** 2 * np.eye(6), error)
            step = float(np.max(np.abs(dq)))
            if step > MAX_STEP_RAD:
                dq *= MAX_STEP_RAD / step
            q = np.clip(q + dq, lower, upper)
        return q, pos_err, axis_err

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
        if len(joints) != 7:
            return Refused(f'expected 7 joint angles, got {len(joints)}')
        pose = self.chain.tip_pose(joints)
        return Ok((tuple(float(v) for v in pose[:3, 3]), quaternion_from_matrix(pose[:3, :3])))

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
        if len(joints) != 7:
            raise ValueError(f'expected 7 joint angles, got {len(joints)}')
        pose = self.chain.tip_pose(joints)
        return (tuple(float(v) for v in pose[:3, 3]), tuple(float(v) for v in pose[:3, 2]))
