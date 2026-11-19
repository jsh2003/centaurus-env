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
L1 tests for centaurus_base.core.arm_interlock (SD5.3, SR-6, SR-5, ADR-008).

Owner role: base motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_base.core.arm_interlock.
Units and frames: seconds on a fake monotonic clock.
Deliberately NOT done here: no ROS (the node wiring is tested in L2 once base_interface exists).
"""

import math

from centaurus_base.core.arm_interlock import ArmStatusSample, check_arm_interlock
from centaurus_base.core.result import Refused
import pytest


MAX_AGE_S = 0.5
JOINT_STATE_TIMEOUT_S = 0.3   # arm.joint_state_timeout_s (proposal)
CONTROL_PERIOD_S = 1 / 20.0   # base.control_rate_hz = 20


def test_fresh_status_in_transport_posture_allows_motion():
    """Allow motion with a fresh ArmStatus that reports the transport posture (SR-6)."""
    assert check_arm_interlock(ArmStatusSample(True, 100.0), 100.2, MAX_AGE_S).ok


def test_boundary_is_still_fresh():
    """Treat an age exactly equal to the limit as fresh (same rule as the watchdog)."""
    assert check_arm_interlock(ArmStatusSample(True, 100.0), 100.0 + MAX_AGE_S, MAX_AGE_S).ok


def test_no_status_yet_refuses():
    """Refuse before the first ArmStatus: the posture is unknown (fail-safe)."""
    result = check_arm_interlock(None, 100.0, MAX_AGE_S)
    assert isinstance(result, Refused) and 'no ArmStatus' in result.reason


def test_stale_status_refuses_with_the_gap():
    """Refuse a stale ArmStatus as a lost arm link, naming the gap (SR-5)."""
    result = check_arm_interlock(ArmStatusSample(True, 100.0), 100.62, MAX_AGE_S)
    assert isinstance(result, Refused)
    assert '0.62 s > 0.50 s' in result.reason and 'SR-5' in result.reason


def test_not_in_transport_posture_refuses():
    """Refuse a fresh ArmStatus outside the transport posture (SR-6)."""
    result = check_arm_interlock(ArmStatusSample(False, 100.0), 100.1, MAX_AGE_S)
    assert isinstance(result, Refused) and 'transport posture' in result.reason


def test_stale_wins_over_old_transport_flag():
    """Do not trust an old 'in transport posture' once the status is stale."""
    assert not check_arm_interlock(ArmStatusSample(True, 100.0), 101.0, MAX_AGE_S).ok


def test_nan_receive_time_counts_as_stale():
    """Treat a NaN receive time as stale instead of fresh."""
    assert not check_arm_interlock(ArmStatusSample(True, math.nan), 100.0, MAX_AGE_S).ok


@pytest.mark.parametrize('bad', [0.0, -0.5, math.nan, math.inf])
def test_invalid_limit_refused(bad):
    """Refuse a limit that would disable the interlock."""
    with pytest.raises(ValueError):
        check_arm_interlock(ArmStatusSample(True, 100.0), 100.0, bad)


def test_kinova_link_loss_stops_base_within_one_second():
    """
    Simulate the ADR-008 chain and check the base stops within 1 s of the last joint state (SR-5).

    The Kinova link drops right after a joint state at t0. arm_interface still publishes ArmStatus
    (5 Hz) while that joint state is fresh, i.e. until t0 + joint_state_timeout; base_interface
    checks the interlock every control period.
    """
    t0 = 100.0
    status_period_s = 0.2
    last_status_rx = max(t0 + k * status_period_s for k in range(10)
                         if k * status_period_s <= JOINT_STATE_TIMEOUT_S)
    t = t0
    while check_arm_interlock(ArmStatusSample(True, last_status_rx), t, MAX_AGE_S).ok:
        t += CONTROL_PERIOD_S
    assert t - t0 < 1.0
