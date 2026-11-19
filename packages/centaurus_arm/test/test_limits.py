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
L1 TDD tests for centaurus_arm.core.limits (SD5.2, SR-3, FR-6).

Written before the implementation. xfail(raises=NotImplementedError, strict=True): green while the
stub raises NotImplementedError; a wrong implementation fails (AssertionError); a correct one
XPASSes and strict=True fails the run until the owner removes the marker (red -> green ->
refactor).

Called by: pytest (colcon test). Calls: centaurus_arm.core.limits.
Units and frames: durations [s], joint angles [rad].
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
"""

import math

from centaurus_arm.core.limits import (check_joint_count, check_joint_limits,
                                       check_move_duration, check_move_limits, soft_limits)
from centaurus_arm.core.result import Ok, Refused
import pytest


def test_refuses_arm_move_shorter_than_8s():
    """Refuse a 7.99 s move with a reason naming both durations and SR-3 (never stretch it)."""
    result = check_move_duration(7.99, 8.0)
    assert isinstance(result, Refused)
    assert '7.99' in result.reason and '8.0' in result.reason and 'SR-3' in result.reason


def test_accepts_exactly_8s_boundary():
    """
    Accept exactly the minimum duration (boundary inclusive).

    Requirement: SR-3.
    """
    assert check_move_duration(8.0, 8.0) == Ok(8.0)


def test_accepts_longer_move_unchanged():
    """
    Return the requested duration unchanged when it is long enough.

    Requirement: SR-3.
    """
    assert check_move_duration(12.5, 8.0) == Ok(12.5)


@pytest.mark.parametrize('duration', [0.0, -1.0, math.nan, math.inf])
def test_refuses_invalid_duration(duration):
    """
    Refuse zero, negative, NaN and infinite durations with a reason.

    Requirement: SR-3.
    """
    result = check_move_duration(duration, 8.0)
    assert isinstance(result, Refused) and result.reason


def test_refuses_wrong_joint_count():
    """
    Refuse a 6-joint vector for the 7-DOF arm, naming both counts.

    Requirement: SR-3.
    """
    result = check_joint_count([0.0] * 6)
    assert isinstance(result, Refused)
    assert '7' in result.reason and '6' in result.reason


def test_joint_limits_inclusive_and_name_joint():
    """
    Accept values exactly on a limit; refuse the first violating joint by its 1-based number.

    Requirement: SR-3.
    """
    lower, upper = [-2.41] * 7, [2.41] * 7
    assert check_joint_limits([2.41] + [0.0] * 6, lower, upper).ok
    result = check_joint_limits([0.0, 0.0, 2.6, 0.0, 0.0, 0.0, 0.0], lower, upper)
    assert isinstance(result, Refused) and 'joint 3' in result.reason


def test_joint_limits_length_mismatch_raises():
    """
    Raise ValueError when positions and limits have different lengths.

    Requirement: SR-3.
    """
    with pytest.raises(ValueError):
        check_joint_limits([0.0] * 7, [-1.0] * 6, [1.0] * 7)


# Clearpath Gen3 URDF (sim and Route B): joints 1, 3, 5, 7 continuous.
INF = math.inf
URDF_LOWER = [-INF, -2.41, -INF, -2.66, -INF, -2.23, -INF]
URDF_UPPER = [INF, 2.41, INF, 2.66, INF, 2.23, INF]
MARGIN = 0.05  # arm.joint_limit_margin_rad, decided 18 Nov
RETRACT = [0.0, -0.3491, 3.1416, -2.5482, 0.0, -0.8727, 1.5708]


def test_soft_limits_move_inwards_and_keep_continuous_joints():
    """Move limited joints inwards by the margin; continuous joints stay infinite."""
    lower, upper = soft_limits(URDF_LOWER, URDF_UPPER, MARGIN)
    assert lower[3] == pytest.approx(-2.61) and upper[1] == pytest.approx(2.36)
    assert upper[5] == pytest.approx(2.18)
    assert lower[0] == -INF and upper[6] == INF


@pytest.mark.parametrize('margin', [-0.01, math.nan, 2.5])
def test_soft_limits_refuse_invalid_margin(margin):
    """Refuse a negative or NaN margin and one that leaves no range."""
    with pytest.raises(ValueError):
        soft_limits(URDF_LOWER, URDF_UPPER, margin)


def test_real_arm_start_of_13_nov_may_move_back_inside():
    """
    Allow Retract from J4 = -2.6514 rad: outside the software limit, inside the URDF limit.

    Real arm 13 Nov; decided 18 Nov: a move whose target is inside is a way back.
    """
    start = [-0.0969, -0.4203, -3.1197, -2.6514, 0.0008, -0.7749, 1.5703]
    assert check_move_limits(start, RETRACT, URDF_LOWER, URDF_UPPER, MARGIN).ok


def test_start_outside_the_description_limit_refused():
    """Refuse any move when the start is outside the URDF limit (Web App first)."""
    start = [0.0, 0.0, 0.0, -2.70, 0.0, 0.0, 0.0]
    result = check_move_limits(start, RETRACT, URDF_LOWER, URDF_UPPER, MARGIN)
    assert isinstance(result, Refused)
    assert 'joint 4' in result.reason and 'Web App' in result.reason


def test_target_between_soft_and_description_limit_refused():
    """Refuse a target in the margin band (J4 = -2.63 rad: inside URDF, outside software)."""
    target = [0.0, 0.0, 0.0, -2.63, 0.0, 0.0, 0.0]
    result = check_move_limits([0.0] * 7, target, URDF_LOWER, URDF_UPPER, MARGIN)
    assert isinstance(result, Refused)
    assert 'software joint limits' in result.reason and 'joint 4' in result.reason


def test_continuous_joints_have_no_limit():
    """Accept any angle on a continuous joint (J3 = 6.28 rad as reported by the sim)."""
    target = [10.0, 0.0, 6.28, 0.0, -9.0, 0.0, 3.2]
    assert check_move_limits([0.0] * 7, target, URDF_LOWER, URDF_UPPER, MARGIN).ok


def test_unknown_start_checks_only_the_target():
    """Check only the target when the start state is not known."""
    assert check_move_limits(None, RETRACT, URDF_LOWER, URDF_UPPER, MARGIN).ok
