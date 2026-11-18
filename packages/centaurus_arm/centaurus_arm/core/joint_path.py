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
Joint path of one MoveArm goal as the JointTrajectoryController drives it (SD5.2, SR-6, ADR-011).

Owner role: arm motion layer (Lartey).

What it does:
    Joints 1, 3, 5 and 7 of the Gen3 are continuous (no limits) in both URDFs we use
    (kortex_description and Clearpath, use_external_cable = false). The Jazzy
    JointTrajectoryController (4.42) reads the URDF and, for continuous joints, shifts the current
    position by multiples of 2 pi towards the first trajectory point: it always takes the SHORT way
    across +-pi (checked in the sim 18 Nov: J3 +3.0 -> -3.0 moved 0.28 rad, not 6.0 rad).
    Joint states of continuous joints are therefore NOT confined to [-pi, pi]: the sim reports the
    accumulated angle (J3 ended at +6.28 for a goal of 0), the Kortex driver wraps to [-pi, pi].
    This module reproduces the controller's path so that arm_interface
      - checks the path the arm really drives (collision check, FR-6 / SR-6),
      - refuses a near half turn of a continuous joint, whose direction would depend on noise.

Called by: arm_interface_node (_execute_move_arm, path check), tests.
Calls: nothing (pure Python).

Units: radians. A joint is continuous when both of its limits are infinite (the convention of
    core.limits.check_joint_limits).

Deliberately NOT done here: no limit check of limited joints (core.limits), no collision check
    (MoveIt check_state_validity on the samples), no multi-point trajectories (arm_interface
    sends exactly one point per goal; the controller wraps only towards the FIRST point).
"""

from collections.abc import Sequence
import math


def wrap_angle(angle_rad: float) -> float:
    """
    Return the angle wrapped to (-pi, pi].

    Parameters
    ----------
    angle_rad
        Any angle [rad].

    Returns
    -------
    float
        Equivalent angle in (-pi, pi].

    """
    wrapped = math.atan2(math.sin(angle_rad), math.cos(angle_rad))
    return math.pi if wrapped == -math.pi else wrapped


def continuous_mask(lower: Sequence[float], upper: Sequence[float]) -> tuple[bool, ...]:
    """
    Return True per joint whose limits are both infinite (continuous joint).

    Parameters
    ----------
    lower
        Lower limits [rad] (continuous: -inf).
    upper
        Upper limits [rad] (continuous: +inf).

    Returns
    -------
    tuple[bool, ...]
        One flag per joint.

    Raises
    ------
    ValueError
        If the lengths differ or only one limit of a joint is infinite.

    """
    if len(lower) != len(upper):
        raise ValueError(f'{len(lower)} lower limits but {len(upper)} upper limits')
    mask = []
    for i, (lo, hi) in enumerate(zip(lower, upper), start=1):
        lo_inf, hi_inf = math.isinf(lo), math.isinf(hi)
        if lo_inf != hi_inf:
            raise ValueError(f'joint {i}: only one limit is infinite ({lo}, {hi})')
        mask.append(lo_inf and hi_inf)
    return tuple(mask)


def effective_goal(start: Sequence[float], goal: Sequence[float],
                   continuous: Sequence[bool]) -> tuple[float, ...]:
    """
    Return the goal as the controller reaches it from start (short way for continuous joints).

    Parameters
    ----------
    start
        Current joint angles [rad] as reported (may be outside [-pi, pi] in the sim).
    goal
        Commanded joint angles [rad].
    continuous
        Continuous flag per joint (continuous_mask).

    Returns
    -------
    tuple[float, ...]
        start + wrap(goal - start) for continuous joints, goal for limited joints.

    Raises
    ------
    ValueError
        If the lengths differ.

    """
    _check_lengths(start, goal, continuous)
    return tuple(s + wrap_angle(g - s) if c else float(g)
                 for s, g, c in zip(start, goal, continuous))


def half_turn_problem(start: Sequence[float], goal: Sequence[float], continuous: Sequence[bool],
                      margin_rad: float) -> str | None:
    """
    Return a reason if a continuous joint would turn by almost exactly half a turn.

    Near pi the short way flips with a few milliradians of noise, so the direction of the sweep
    (and the path that was collision-checked) is not determined.

    Parameters
    ----------
    start
        Current joint angles [rad].
    goal
        Commanded joint angles [rad].
    continuous
        Continuous flag per joint.
    margin_rad
        arm.half_turn_margin_rad [rad], > 0: refuse when |wrap(goal - start)| > pi - margin.

    Returns
    -------
    str | None
        None if every continuous joint has a determined direction, else a reason naming the
        first such joint (1-based), e.g. 'joint 3 would turn 3.10 rad, within 0.10 rad of a half
        turn: direction not determined; move in two steps (ADR-011)'.

    Raises
    ------
    ValueError
        If the lengths differ or margin_rad is not in (0, pi).

    """
    _check_lengths(start, goal, continuous)
    if not 0.0 < margin_rad < math.pi:
        raise ValueError(f'arm.half_turn_margin_rad must be in (0, pi), got {margin_rad}')
    for i, (s, g, c) in enumerate(zip(start, goal, continuous), start=1):
        if c:
            turn = abs(wrap_angle(g - s))
            if turn > math.pi - margin_rad:
                return (f'joint {i} would turn {turn:.2f} rad, within {margin_rad:.2f} rad of a '
                        'half turn: direction not determined; move in two steps (ADR-011)')
    return None


def interpolate(start: Sequence[float], goal: Sequence[float], continuous: Sequence[bool],
                steps: int) -> list[tuple[float, ...]]:
    """
    Return samples along the path the controller drives, start and end included.

    The controller interpolates each joint independently from start to the effective goal, so
    the samples lie on the straight line in joint space between them (the timing profile does not
    change the swept positions).

    Parameters
    ----------
    start
        Current joint angles [rad].
    goal
        Commanded joint angles [rad].
    continuous
        Continuous flag per joint.
    steps
        Number of segments (>= 1); steps + 1 samples are returned.

    Returns
    -------
    list[tuple[float, ...]]
        Joint vectors from start to effective_goal(start, goal, continuous).

    Raises
    ------
    ValueError
        If the lengths differ or steps < 1.

    """
    if steps < 1:
        raise ValueError(f'steps must be >= 1, got {steps}')
    end = effective_goal(start, goal, continuous)
    return [tuple(s + (e - s) * k / steps for s, e in zip(start, end))
            for k in range(steps + 1)]


def _check_lengths(start: Sequence[float], goal: Sequence[float],
                   continuous: Sequence[bool]) -> None:
    """Raise ValueError unless start, goal and continuous have the same length."""
    if not len(start) == len(goal) == len(continuous):
        raise ValueError(f'length mismatch: start {len(start)}, goal {len(goal)}, '
                         f'continuous {len(continuous)}')
