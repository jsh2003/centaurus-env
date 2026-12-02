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
L1 TDD tests for centaurus_arm.core.transport_check (SD5.2, SR-6).

xfail(raises=NotImplementedError, strict=True) until implemented (see test_limits.py docstring).
Edge cases: exact tolerance boundary and angle wrap at +-pi.

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.transport_check.
Units and frames: joint angles [rad].
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

import math

from centaurus_arm.core.transport_check import (arrival_problem, is_in_transport_posture,
                                                joint_deviation)
import pytest


TRANSPORT = [0.0, -0.35, 3.14, -2.54, 0.0, -0.87, 1.57]


def test_in_posture_when_equal():
    """
    Report in transport posture when the joints equal the pose.

    Requirement: SR-6.
    """
    assert is_in_transport_posture(TRANSPORT, TRANSPORT, 0.05)


def test_tolerance_boundary_is_inclusive():
    """
    Accept a deviation of exactly the tolerance, refuse slightly more.

    Requirement: SR-6.
    """
    on_boundary = list(TRANSPORT)
    on_boundary[3] += 0.05
    assert is_in_transport_posture(on_boundary, TRANSPORT, 0.05 + 1e-12)
    beyond = list(TRANSPORT)
    beyond[3] += 0.0501
    assert not is_in_transport_posture(beyond, TRANSPORT, 0.05)


def test_angle_wrap_at_pi():
    """
    Treat pi - 0.01 and -pi + 0.01 as 0.02 rad apart (continuous joints).

    Requirement: SR-6.
    """
    deviation = joint_deviation([math.pi - 0.01], [-math.pi + 0.01])
    assert deviation == [pytest.approx(0.02)]
    current = list(TRANSPORT)
    reference = list(TRANSPORT)
    current[2], reference[2] = math.pi - 0.01, -math.pi + 0.01
    assert is_in_transport_posture(current, reference, 0.05)


def test_one_joint_out_of_tolerance_is_enough():
    """Report NOT in posture if a single joint is out of tolerance (SR-6 is conservative)."""
    current = list(TRANSPORT)
    current[6] += 0.2
    assert not is_in_transport_posture(current, TRANSPORT, 0.05)


def test_length_mismatch_raises():
    """
    Raise ValueError when the joint vectors differ in length.

    Requirement: SR-6.
    """
    with pytest.raises(ValueError):
        joint_deviation([0.0] * 6, [0.0] * 7)


def test_negative_tolerance_raises():
    """
    Raise ValueError for a negative tolerance.

    Requirement: SR-6.
    """
    with pytest.raises(ValueError):
        is_in_transport_posture(TRANSPORT, TRANSPORT, -0.1)


def test_arrival_within_tolerance_is_empty():
    """Return '' when every joint is within the arrival tolerance (FR-5)."""
    goal = [0.0, -0.35, 3.14, -2.51, 0.0, -0.87, 1.57]
    current = [q + 0.02 for q in goal]
    assert arrival_problem(current, goal, 0.035) == ''


def test_arrival_names_the_worst_joint_and_wraps():
    """Name the joint furthest from the goal; a full turn counts as arrived (FR-5, F1)."""
    goal = [0.0, -0.35, 3.14, -2.51, 0.0, -0.87, 1.57]
    current = list(goal)
    current[2] -= 2 * math.pi        # continuous joint reported one turn away: arrived
    current[1] += math.radians(12.4)  # soak 1 on 2 Dec: J2 stopped about 12 deg short
    problem = arrival_problem(current, goal, 0.035)
    assert 'joint 2' in problem and '12.4' in problem and 'FR-5' in problem
