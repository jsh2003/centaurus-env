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
L1 tests for centaurus_base.core.operator_link (SD5.3, SR-5, change of 2 Dec 2026).

Owner role: base motion layer (Lartey) (module under test), SR-5 owner Hof.
Called by: pytest (colcon test). Calls: centaurus_base.core.operator_link.
Units and frames: seconds on a fake monotonic clock.
Deliberately NOT done here: no ROS (the node wiring is tested in test_base_interface_node.py).
"""

import math

from centaurus_base.core.operator_link import check_operator_link
import pytest

MAX_AGE_S = 0.5  # task.operator_heartbeat_timeout_s


def test_fresh_heartbeat_allows_driving():
    """Allow driving with an operator heartbeat younger than the timeout (SR-5)."""
    assert check_operator_link(100.0, 100.3, MAX_AGE_S).ok


def test_exactly_the_limit_is_still_fresh():
    """Treat an age equal to the limit as fresh (same rule as core.watchdog)."""
    assert check_operator_link(100.0, 100.5, MAX_AGE_S).ok


@pytest.mark.parametrize('last, now', [(None, 1.0), (100.0, 100.51), (100.0, math.nan)])
def test_missing_or_stale_heartbeat_refuses_with_sr5(last, now):
    """Refuse without any heartbeat, with a stale one or with a NaN age; name SR-5."""
    result = check_operator_link(last, now, MAX_AGE_S)
    assert not result.ok and 'SR-5' in result.reason and 'operator' in result.reason
