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
    given) in common.yaml. Two sets of joint limits are used
    (decided 19 Nov): the SOFTWARE limits from arm.soft_joint_lower_deg / _upper_deg (Kortex Web
    App: J2 +-120 deg, J4 +-145 deg, J6 +-120 deg, other joints continuous) for targets, and the
    limits of the robot description the arm runs with (core.urdf_limits; Clearpath URDF: J2
    +-2.41, J4 +-2.66, J6 +-2.23 rad) for the start state. The software limits must lie inside
    the description limits (check_soft_inside_description).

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


def soft_limits_from_deg(lower_deg: Sequence[float], upper_deg: Sequence[float]
                         ) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """
    Convert the software joint limits from the target YAML (degrees) to radians.

    The values are arm.soft_joint_lower_deg / arm.soft_joint_upper_deg (decided 19 Nov from the
    Kortex Web App: J2 +-120 deg, J4 +-145 deg, J6 +-120 deg; J1, J3, J5, J7 continuous = inf).

    Parameters
    ----------
    lower_deg
        Lower software limits [deg] per joint (continuous joints: -inf).
    upper_deg
        Upper software limits [deg] per joint (continuous joints: +inf).

    Returns
    -------
    tuple[tuple[float, ...], tuple[float, ...]]
        (soft_lower, soft_upper) in radians; infinite values stay infinite.

    Raises
    ------
    ValueError
        On a length mismatch, NaN, or a joint whose lower limit is not below its upper limit.

    """
    if len(lower_deg) != len(upper_deg):
        raise ValueError(f'{len(lower_deg)} lower but {len(upper_deg)} upper software limits')
    soft_lower, soft_upper = [], []
    for i, (lo, hi) in enumerate(zip(lower_deg, upper_deg), start=1):
        lo, hi = float(lo), float(hi)
        if math.isnan(lo) or math.isnan(hi) or not lo < hi:
            raise ValueError(f'joint {i}: software limits [{lo}, {hi}] deg are not a range')
        soft_lower.append(math.radians(lo))
        soft_upper.append(math.radians(hi))
    return tuple(soft_lower), tuple(soft_upper)


def check_soft_inside_description(soft_lower: Sequence[float], soft_upper: Sequence[float],
                                  lower: Sequence[float], upper: Sequence[float]) -> Result:
    """
    Refuse software limits that do not lie inside the robot-description limits (WP1, 19 Nov).

    A software limit outside the description would let a target pass our check that the
    controller then refuses or, worse, drives to a joint stop. A continuous software joint
    (infinite limits) needs a continuous description joint.

    Parameters
    ----------
    soft_lower
        Software lower limits [rad] (core.limits.soft_limits_from_deg).
    soft_upper
        Software upper limits [rad].
    lower
        Lower limits [rad] of the robot description in use (continuous: -inf).
    upper
        Upper limits [rad] of the robot description in use (continuous: +inf).

    Returns
    -------
        Ok((soft_lower, soft_upper)) or Refused naming the first joint whose software range is
        not inside the description range.

    Raises
    ------
    ValueError
        If the four sequences have different lengths.

    """
    if not len(soft_lower) == len(soft_upper) == len(lower) == len(upper):
        raise ValueError('software and description limits have different lengths')
    for i, (slo, shi, lo, hi) in enumerate(zip(soft_lower, soft_upper, lower, upper), start=1):
        if not (lo <= slo and shi <= hi):
            return Refused(f'joint {i}: software limits [{slo:.3f}, {shi:.3f}] rad not inside '
                           f'the robot description limits [{lo:.3f}, {hi:.3f}] rad '
                           f'(arm.soft_joint_lower_deg / arm.soft_joint_upper_deg)')
    return Ok((tuple(float(v) for v in soft_lower), tuple(float(v) for v in soft_upper)))


def check_move_limits(start: Sequence[float] | None, target: Sequence[float],
                      soft_lower: Sequence[float], soft_upper: Sequence[float],
                      lower: Sequence[float], upper: Sequence[float]) -> Result:
    """
    Check one MoveArm goal against the joint limits (rule of 18 Nov, limits of 19 Nov).

    - The TARGET must lie inside the software limits (arm.soft_joint_*_deg, Kortex Web App).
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
    soft_lower
        Software lower limits [rad] (continuous: -inf).
    soft_upper
        Software upper limits [rad] (continuous: +inf).
    lower
        Lower limits [rad] of the robot description in use (continuous: -inf).
    upper
        Upper limits [rad] of the robot description in use (continuous: +inf).

    Returns
    -------
        Ok(tuple(target)) or Refused with the joint, its value and the violated limits.

    Raises
    ------
    ValueError
        On a length mismatch.

    """
    if start is not None:
        outside = check_joint_limits(start, lower, upper)
        if not outside.ok:
            return Refused(f'start state outside the robot description limits: '
                           f'{outside.reason}; move the arm back by hand (Kortex Web App) first')
    inside = check_joint_limits(target, soft_lower, soft_upper)
    if not inside.ok:
        return Refused(f'target outside the software joint limits (arm.soft_joint_*_deg): '
                       f'{inside.reason}')
    return inside
