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
L1 tests for centaurus_arm.core.link_check (SD5.2, SR-5, ADR-008).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.link_check.
Units and frames: seconds on a fake monotonic clock.
Deliberately NOT done here: no ROS (the node wiring is tested in L2 once arm_interface exists).
"""

import math

from centaurus_arm.core.link_check import joint_state_problem
import pytest


TIMEOUT_S = 0.3


def test_fresh_joint_state_has_no_problem():
    """Report nothing while the last complete joint state is younger than the timeout."""
    assert joint_state_problem(100.0, 100.1, TIMEOUT_S) is None


def test_boundary_is_still_fresh():
    """Treat a gap exactly equal to the timeout as fresh (same rule as the base watchdog)."""
    assert joint_state_problem(100.0, 100.0 + TIMEOUT_S, TIMEOUT_S) is None


def test_stale_joint_state_names_the_gap():
    """Name the measured gap and SR-5 once the joint state is older than the timeout."""
    reason = joint_state_problem(100.0, 100.42, TIMEOUT_S)
    assert reason is not None
    assert '0.42 s > 0.30 s' in reason and 'SR-5' in reason


def test_no_joint_state_yet_is_a_problem():
    """Refuse to report a posture before the first complete joint state (fail-safe)."""
    assert 'no complete arm joint state yet' in joint_state_problem(None, 100.0, TIMEOUT_S)


def test_nan_time_counts_as_stale():
    """Treat a NaN receive time as stale instead of fresh."""
    assert joint_state_problem(math.nan, 100.0, TIMEOUT_S) is not None


@pytest.mark.parametrize('bad', [0.0, -0.1, math.nan, math.inf])
def test_invalid_timeout_refused(bad):
    """Refuse a timeout that would disable the check."""
    with pytest.raises(ValueError):
        joint_state_problem(100.0, 100.0, bad)
