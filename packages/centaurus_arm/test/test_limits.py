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

from centaurus_arm.core.limits import check_joint_count, check_joint_limits, check_move_duration
from centaurus_arm.core.result import Ok, Refused
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.2: arm limits not implemented')


@tdd_red
def test_refuses_arm_move_shorter_than_8s():
    """Refuse a 7.99 s move with a reason naming both durations and SR-3 (never stretch it)."""
    result = check_move_duration(7.99, 8.0)
    assert isinstance(result, Refused)
    assert '7.99' in result.reason and '8.0' in result.reason and 'SR-3' in result.reason


@tdd_red
def test_accepts_exactly_8s_boundary():
    """
    Accept exactly the minimum duration (boundary inclusive).

    Requirement: SR-3.
    """
    assert check_move_duration(8.0, 8.0) == Ok(8.0)


@tdd_red
def test_accepts_longer_move_unchanged():
    """
    Return the requested duration unchanged when it is long enough.

    Requirement: SR-3.
    """
    assert check_move_duration(12.5, 8.0) == Ok(12.5)


@tdd_red
@pytest.mark.parametrize('duration', [0.0, -1.0, math.nan, math.inf])
def test_refuses_invalid_duration(duration):
    """
    Refuse zero, negative, NaN and infinite durations with a reason.

    Requirement: SR-3.
    """
    result = check_move_duration(duration, 8.0)
    assert isinstance(result, Refused) and result.reason


@tdd_red
def test_refuses_wrong_joint_count():
    """
    Refuse a 6-joint vector for the 7-DOF arm, naming both counts.

    Requirement: SR-3.
    """
    result = check_joint_count([0.0] * 6)
    assert isinstance(result, Refused)
    assert '7' in result.reason and '6' in result.reason


@tdd_red
def test_joint_limits_inclusive_and_name_joint():
    """
    Accept values exactly on a limit; refuse the first violating joint by its 1-based number.

    Requirement: SR-3.
    """
    lower, upper = [-2.41] * 7, [2.41] * 7
    assert check_joint_limits([2.41] + [0.0] * 6, lower, upper).ok
    result = check_joint_limits([0.0, 0.0, 2.6, 0.0, 0.0, 0.0, 0.0], lower, upper)
    assert isinstance(result, Refused) and 'joint 3' in result.reason


@tdd_red
def test_joint_limits_length_mismatch_raises():
    """
    Raise ValueError when positions and limits have different lengths.

    Requirement: SR-3.
    """
    with pytest.raises(ValueError):
        check_joint_limits([0.0] * 7, [-1.0] * 6, [1.0] * 7)
