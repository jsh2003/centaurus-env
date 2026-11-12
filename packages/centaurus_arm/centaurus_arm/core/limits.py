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
    given) in common.yaml.

Called by: arm_interface_node before any trajectory is sent; ik_backend implementations for the
    joint limits of a solution.
Calls: centaurus_arm.core.result.

Units: seconds, radians.

Deliberately NOT done here: no velocity/acceleration limits of the controller (enforced by the
    controller / Kortex), no collision checking (MoveIt, FR-6).
"""

from collections.abc import Sequence

from centaurus_arm.core.result import Result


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
    # TODO(SD5.2): 1. refuse non-finite or <= 0 with reason 'invalid duration ...'
    # TODO(SD5.2): 2. refuse duration_s < min_duration_s with both numbers and 'SR-3' in the reason
    # TODO(SD5.2): 3. return Ok(duration_s)
    raise NotImplementedError('SD5.2: check_move_duration')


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
    # TODO(SD5.2): 1. compare len(positions) with expected, refuse with both numbers
    # TODO(SD5.2): 2. return Ok(tuple(float(p) for p in positions))
    raise NotImplementedError('SD5.2: check_joint_count')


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
    # TODO(SD5.2): 1. raise ValueError on length mismatch
    # TODO(SD5.2): 2. loop i, (q, lo, hi): if not lo <= q <= hi -> Refused with joint i + 1
    # TODO(SD5.2): 3. return Ok(tuple(positions))
    raise NotImplementedError('SD5.2: check_joint_limits')
