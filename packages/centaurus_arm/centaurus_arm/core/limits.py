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
Arm safety limits: minimum move duration and joint limits (SD5.2, SR-3, FR-6).

Owner role: arm motion layer (Lartey); limit values reviewed by safety (Rico).

What it does:
    Pure checks that REFUSE a request with a reason when it violates a limit (SR-3: never silently
    stretch a 5 s request to 8 s). The minimum duration comes from arm.min_move_duration_s (8.0 s,
    given) in common.yaml. Joint limits come from the robot description the arm runs with
    (core.urdf_limits; Route B / sim: Clearpath URDF, joint 4 +-2.66 rad), moved inwards by
    arm.joint_limit_margin_rad (0.05 rad, decided 18 Nov) for targets.

Called by: arm_interface_node before any trajectory is sent; ik_backend implementations for the
    joint limits of a solution.
Calls: centaurus_arm.core.result.

Units: seconds, radians.

Deliberately NOT done here: no velocity/acceleration limits of the controller (enforced by the
    controller / Kortex), no collision checking (MoveIt, FR-6).
"""

from collections.abc import Sequence
import math

from centaurus_arm.core.result import Ok, Refused, Result


def check_move_duration(duration_s: float, min_duration_s: float) -> Result:
    """
    Refuse a movement shorter than the minimum duration.

    Parameters
    ----------
    duration_s
        Requested duration [s] from MoveArm.Goal.duration_s.
    min_duration_s
        Minimum allowed duration [s] (arm.min_move_duration_s, 8.0).

    Returns
    -------
        Ok(duration_s) if duration_s >= min_duration_s (boundary inclusive: exactly 8.0 s is
        accepted); Refused('duration 5.0 s < minimum 8.0 s (SR-3)') otherwise, also for NaN,
        infinite or non-positive values.

    """
    if not (math.isfinite(duration_s) and duration_s > 0.0):
        return Refused(f'invalid duration {duration_s} s: must be a positive number (SR-3)')
    if duration_s < min_duration_s:
        return Refused(f'duration {duration_s} s < minimum {min_duration_s} s (SR-3)')
    return Ok(duration_s)


def check_joint_count(positions: Sequence[float], expected: int = 7) -> Result:
    """
    Refuse a joint vector of the wrong length.

    Parameters
    ----------
    positions
        Joint angles [rad].
    expected
        Required length (7 for the Gen3).

    Returns
    -------
        Ok(tuple(positions)) or Refused('expected 7 joint positions, got 6').

    """
    if len(positions) != expected:
        return Refused(f'expected {expected} joint positions, got {len(positions)}')
    return Ok(tuple(float(p) for p in positions))


def check_joint_limits(positions: Sequence[float], lower: Sequence[float],
                       upper: Sequence[float]) -> Result:
    """
    Refuse joint angles outside [lower, upper] (bounds inclusive).

    Parameters
    ----------
    positions
        Joint angles [rad].
    lower
        Lower limits [rad] per joint (continuous joints: -inf).
    upper
        Upper limits [rad] per joint (continuous joints: +inf).

    Returns
    -------
        Ok(tuple(positions)) or Refused naming the first violating joint (1-based), its value and
        its limits, e.g. 'joint 3 = 2.60 rad outside [-2.41, 2.41]'.

    Raises
    ------
    ValueError
        If the three sequences have different lengths.

    """
    if not len(positions) == len(lower) == len(upper):
        raise ValueError(f'length mismatch: {len(positions)} positions, {len(lower)} lower, '
                         f'{len(upper)} upper limits')
    for i, (q, lo, hi) in enumerate(zip(positions, lower, upper), start=1):
        if not lo <= q <= hi:  # written so that NaN is refused too
            return Refused(f'joint {i} = {q:.2f} rad outside [{lo:.2f}, {hi:.2f}]')
    return Ok(tuple(float(q) for q in positions))


def soft_limits(lower: Sequence[float], upper: Sequence[float],
                margin_rad: float) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """
    Return the software limits: the description's limits moved inwards by margin_rad.

    Continuous joints (infinite limits) stay infinite.

    Parameters
    ----------
    lower
        Lower limits [rad] of the robot description in use (continuous: -inf).
    upper
        Upper limits [rad] of the robot description in use (continuous: +inf).
    margin_rad
        arm.joint_limit_margin_rad [rad], >= 0 (decided 18 Nov: 0.05 rad).

    Returns
    -------
    tuple[tuple[float, ...], tuple[float, ...]]
        (soft_lower, soft_upper).

    Raises
    ------
    ValueError
        On a length mismatch, a negative or non-finite margin, or a margin that leaves no range.

    """
    if len(lower) != len(upper):
        raise ValueError(f'{len(lower)} lower but {len(upper)} upper limits')
    if not (math.isfinite(margin_rad) and margin_rad >= 0.0):
        raise ValueError(f'arm.joint_limit_margin_rad must be >= 0, got {margin_rad}')
    soft_lower, soft_upper = [], []
    for i, (lo, hi) in enumerate(zip(lower, upper), start=1):
        new_lo = lo if math.isinf(lo) else lo + margin_rad
        new_hi = hi if math.isinf(hi) else hi - margin_rad
        if not new_lo < new_hi:
            raise ValueError(f'joint {i}: margin {margin_rad} rad leaves no range in '
                             f'[{lo}, {hi}]')
        soft_lower.append(float(new_lo))
        soft_upper.append(float(new_hi))
    return tuple(soft_lower), tuple(soft_upper)


def check_move_limits(start: Sequence[float] | None, target: Sequence[float],
                      lower: Sequence[float], upper: Sequence[float],
                      margin_rad: float) -> Result:
    """
    Check one MoveArm goal against the joint limits (decided 18 Nov 2026).

    - The TARGET must lie inside the software limits (description limits minus margin_rad).
    - The START may lie between the software and the description limit: the move is then a
      way back inside (joint space is interpolated in a straight line for limited joints).
    - A START outside the description limit is refused: bring the arm back by hand (Kortex Web
      App) first.

    Parameters
    ----------
    start
        Current joint angles [rad]; None = not known (only the target is checked).
    target
        Commanded joint angles [rad].
    lower
        Lower limits [rad] of the robot description in use (continuous: -inf).
    upper
        Upper limits [rad] of the robot description in use (continuous: +inf).
    margin_rad
        arm.joint_limit_margin_rad [rad].

    Returns
    -------
        Ok(tuple(target)) or Refused with the joint, its value and the violated limits.

    Raises
    ------
    ValueError
        On a length mismatch or an invalid margin (see soft_limits).

    """
    soft_lower, soft_upper = soft_limits(lower, upper, margin_rad)
    if start is not None:
        outside = check_joint_limits(start, lower, upper)
        if not outside.ok:
            return Refused(f'start state outside the robot description limits: '
                           f'{outside.reason}; move the arm back by hand (Kortex Web App) first')
    inside = check_joint_limits(target, soft_lower, soft_upper)
    if not inside.ok:
        return Refused(f'target outside the software joint limits (description limits minus '
                       f'{margin_rad} rad): {inside.reason}')
    return inside
