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
L1 TDD tests for centaurus_base.core.goal_check (SD5.3, FR-4).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).
Edge cases: exact tolerance boundaries (10 cm, 5 deg) and heading across +-pi.

Called by: pytest (colcon test). Calls: centaurus_base.core.goal_check.
Units and frames: m, rad; tolerances in m and deg.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

import math

from centaurus_base.core.geometry import Pose2D
from centaurus_base.core.goal_check import goal_error, is_goal_reached
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: goal check not implemented')

GOAL = Pose2D(0.0, 0.0, 0.0)


@tdd_red
def test_reports_arrival_only_within_10cm_5deg(tolerance):
    """Arrive only when BOTH 10 cm and 5 deg hold; exactly on the boundary counts (FR-4)."""
    assert is_goal_reached(Pose2D(0.10, 0.0, 0.0), GOAL, tolerance)
    assert is_goal_reached(Pose2D(0.0, 0.0, math.radians(5.0)), GOAL, tolerance)
    assert is_goal_reached(Pose2D(0.06, 0.08, math.radians(-5.0)), GOAL, tolerance)
    assert not is_goal_reached(Pose2D(0.1001, 0.0, 0.0), GOAL, tolerance)
    assert not is_goal_reached(Pose2D(0.0, 0.0, math.radians(5.01)), GOAL, tolerance)
    assert not is_goal_reached(Pose2D(0.05, 0.0, math.radians(6.0)), GOAL, tolerance)
    assert not is_goal_reached(Pose2D(0.2, 0.0, 0.0), GOAL, tolerance)


@tdd_red
def test_heading_error_across_pi(tolerance):
    """
    Arrive at goal yaw pi from yaw -pi + 4 deg (4 deg error, not 356 deg).

    Requirement: FR-4.
    """
    pose = Pose2D(0.0, 0.0, -math.pi + math.radians(4.0))
    assert is_goal_reached(pose, Pose2D(0.0, 0.0, math.pi), tolerance)


@tdd_red
def test_goal_error_values():
    """
    Return the distance in metres and the absolute heading error in degrees.

    Requirement: FR-4.
    """
    distance, heading = goal_error(Pose2D(0.3, 0.4, math.radians(-10.0)), GOAL)
    assert distance == pytest.approx(0.5)
    assert heading == pytest.approx(10.0)
