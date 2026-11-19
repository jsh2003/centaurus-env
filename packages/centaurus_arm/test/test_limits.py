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
                                       check_move_duration, check_move_limits,
                                       check_soft_inside_description, soft_limits_from_deg)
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
# Software limits decided 19 Nov (Kortex Web App; J4 145 deg instead of the Web App's 148 deg).
SOFT_LOWER_DEG = [-INF, -120.0, -INF, -145.0, -INF, -120.0, -INF]
SOFT_UPPER_DEG = [INF, 120.0, INF, 145.0, INF, 120.0, INF]
SOFT_LOWER, SOFT_UPPER = soft_limits_from_deg(SOFT_LOWER_DEG, SOFT_UPPER_DEG)
LIMITS = (SOFT_LOWER, SOFT_UPPER, URDF_LOWER, URDF_UPPER)
# Transport pose of named_poses.yaml (Retract-like, J4 = -144 deg inside the software limit).
TRANSPORT = [0.0, -0.3491, 3.1416, -2.5133, 0.0, -0.8727, 1.5708]


def test_soft_limits_from_deg_convert_and_keep_continuous_joints():
    """Convert degrees to radians; continuous joints stay infinite."""
    assert SOFT_LOWER[3] == pytest.approx(math.radians(-145.0))
    assert SOFT_UPPER[1] == pytest.approx(math.radians(120.0))
    assert SOFT_LOWER[0] == -INF and SOFT_UPPER[6] == INF


@pytest.mark.parametrize('lower, upper', [
    ([0.0] * 7, [1.0] * 6),                 # length mismatch
    ([math.nan] + [0.0] * 6, [1.0] * 7),    # NaN
    ([10.0] + [0.0] * 6, [5.0] + [1.0] * 6),  # no range
])
def test_soft_limits_from_deg_refuse_invalid_values(lower, upper):
    """Refuse a length mismatch, NaN and a lower limit above the upper one."""
    with pytest.raises(ValueError):
        soft_limits_from_deg(lower, upper)


def test_decided_software_limits_lie_inside_the_clearpath_urdf():
    """Accept the 19 Nov software limits against the Clearpath URDF (J4 145 deg < 2.66 rad)."""
    assert check_soft_inside_description(SOFT_LOWER, SOFT_UPPER, URDF_LOWER, URDF_UPPER).ok


def test_software_limit_outside_the_description_refused():
    """Refuse J6 = +-130 deg: wider than the URDF's +-2.23 rad (127.8 deg)."""
    lower, upper = soft_limits_from_deg([-INF, -120, -INF, -145, -INF, -130, -INF],
                                        [INF, 120, INF, 145, INF, 130, INF])
    result = check_soft_inside_description(lower, upper, URDF_LOWER, URDF_UPPER)
    assert isinstance(result, Refused) and 'joint 6' in result.reason


def test_continuous_software_joint_on_a_limited_description_joint_refused():
    """Refuse an unlimited software J2 when the description limits J2."""
    lower, upper = soft_limits_from_deg([-INF] * 7, [INF] * 7)
    result = check_soft_inside_description(lower, upper, URDF_LOWER, URDF_UPPER)
    assert isinstance(result, Refused) and 'joint 2' in result.reason


def test_real_arm_start_of_13_nov_may_move_back_inside():
    """
    Allow a move from J4 = -2.6514 rad: outside the software limit, inside the URDF limit.

    Real arm 13 Nov; decided 18 Nov: a move whose target is inside is a way back.
    """
    start = [-0.0969, -0.4203, -3.1197, -2.6514, 0.0008, -0.7749, 1.5703]
    assert check_move_limits(start, TRANSPORT, *LIMITS).ok


def test_start_outside_the_description_limit_refused():
    """Refuse any move when the start is outside the URDF limit (Web App first)."""
    start = [0.0, 0.0, 0.0, -2.70, 0.0, 0.0, 0.0]
    result = check_move_limits(start, TRANSPORT, *LIMITS)
    assert isinstance(result, Refused)
    assert 'joint 4' in result.reason and 'Web App' in result.reason


def test_kinova_retract_is_outside_the_software_limit():
    """Refuse Kinova's Retract as a target: J4 = -146.0 deg is outside +-145 deg (19 Nov)."""
    retract = [0.0, math.radians(-20.0), math.pi, math.radians(-146.0), 0.0,
               math.radians(-50.0), math.pi / 2]
    result = check_move_limits([0.0] * 7, retract, *LIMITS)
    assert isinstance(result, Refused)
    assert 'software joint limits' in result.reason and 'joint 4' in result.reason


def test_target_on_the_software_limit_accepted():
    """Accept J2 = 120 deg exactly (bounds inclusive)."""
    target = [0.0, math.radians(120.0), 0.0, 0.0, 0.0, 0.0, 0.0]
    assert check_move_limits([0.0] * 7, target, *LIMITS).ok


def test_continuous_joints_have_no_limit():
    """Accept any angle on a continuous joint (J3 = 6.28 rad as reported by the sim)."""
    target = [10.0, 0.0, 6.28, 0.0, -9.0, 0.0, 3.2]
    assert check_move_limits([0.0] * 7, target, *LIMITS).ok


def test_unknown_start_checks_only_the_target():
    """Check only the target when the start state is not known."""
    assert check_move_limits(None, TRANSPORT, *LIMITS).ok
