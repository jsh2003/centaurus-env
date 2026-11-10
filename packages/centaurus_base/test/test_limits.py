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
L1 TDD tests for centaurus_base.core.limits (SD5.3, SR-3).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).

Called by: pytest (colcon test). Calls: centaurus_base.core.limits.
Units and frames: m/s, rad/s, s.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

import math

from centaurus_base.core.controller import Twist2D, VelocityLimits
from centaurus_base.core.limits import base_time_limit_s, check_command, check_configured_limits
from centaurus_base.core.result import Ok, Refused
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: base limits not implemented')


@tdd_red
def test_refuses_configured_speed_above_hard_limit():
    """Refuse base.max_linear_speed_mps = 0.15 with both numbers and SR-3 in the reason."""
    result = check_configured_limits(VelocityLimits(0.15, 0.1))
    assert isinstance(result, Refused)
    assert '0.15' in result.reason and '0.1' in result.reason and 'SR-3' in result.reason


@tdd_red
def test_accepts_configured_limits_on_boundary(limits):
    """
    Accept exactly 0.1 m/s and 0.1 rad/s.

    Requirement: SR-3.
    """
    assert check_configured_limits(limits) == Ok(limits)


@tdd_red
@pytest.mark.parametrize('bad', [0.0, -0.1, math.nan])
def test_refuses_non_positive_or_nan_limits(bad):
    """
    Refuse zero, negative and NaN limits.

    Requirement: SR-3.
    """
    assert isinstance(check_configured_limits(VelocityLimits(bad, 0.1)), Refused)


@tdd_red
def test_refuses_command_above_limit_never_clips(limits):
    """Refuse 0.11 m/s instead of clipping it to 0.1 m/s (SR-3)."""
    result = check_command(Twist2D(0.11, 0.0, 0.0), limits)
    assert isinstance(result, Refused) and 'SR-3' in result.reason


@tdd_red
def test_refuses_diagonal_command_by_norm(limits):
    """
    Refuse (0.08, 0.08): each component is below 0.1 but the norm is 0.113 m/s.

    Requirement: SR-3.
    """
    assert isinstance(check_command(Twist2D(0.08, 0.08, 0.0), limits), Refused)


@tdd_red
def test_refuses_yaw_rate_above_limit(limits):
    """
    Refuse |wz| above 0.1 rad/s in both directions.

    Requirement: SR-3.
    """
    assert isinstance(check_command(Twist2D(0.0, 0.0, -0.12), limits), Refused)


@tdd_red
def test_accepts_command_on_boundary(limits):
    """
    Accept a command whose norm is exactly 0.1 m/s.

    Requirement: SR-3.
    """
    command = Twist2D(0.06, 0.08, 0.1)
    assert check_command(command, limits) == Ok(command)


@tdd_red
def test_time_limit_formula(limits):
    """
    Compute 2 * (1.0 / 0.1 + 0.5 / 0.1) + 10 = 40 s.

    Requirement: SR-3.
    """
    assert base_time_limit_s(1.0, -0.5, limits) == pytest.approx(40.0)


@tdd_red
def test_time_limit_rejects_negative_distance(limits):
    """
    Raise ValueError for a negative distance.

    Requirement: SR-3.
    """
    with pytest.raises(ValueError):
        base_time_limit_s(-1.0, 0.0, limits)
