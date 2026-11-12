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
L1 TDD tests for centaurus_arm.core.ik_backend.NumericIkBackend (SD5.2, FR-3, FR-6).

xfail(raises=NotImplementedError, strict=True) until implemented (see test_limits.py docstring).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.ik_backend.
Units and frames: positions [m] in the arm base frame, joint angles [rad].
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

import math

from centaurus_arm.core.ik_backend import IkRequest, NumericIkBackend
from centaurus_arm.core.result import Refused
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.2: numeric IK not implemented')

LOWER = [-math.inf, -2.41, -math.inf, -2.66, -math.inf, -2.23, -math.inf]  # test values [rad]
UPPER = [math.inf, 2.41, math.inf, 2.66, math.inf, 2.23, math.inf]


def make_backend() -> NumericIkBackend:
    """Return a backend with the Gen3 reach and test joint limits."""
    return NumericIkBackend(reach_m=0.902, joint_lower=LOWER, joint_upper=UPPER)


@tdd_red
def test_unreachable_target_refused_with_reason():
    """Refuse a target beyond the 0.902 m reach and name both distances (FR-3)."""
    result = make_backend().solve(IkRequest((0.95, 0.0, 0.0), (0.0, 0.0, -1.0)))
    assert isinstance(result, Refused)
    assert '0.95' in result.reason and '0.90' in result.reason


@tdd_red
def test_non_unit_tool_axis_refused():
    """
    Refuse a tool axis that is not a unit vector.

    Requirement: FR-3.
    """
    result = make_backend().solve(IkRequest((0.4, 0.0, 0.3), (0.0, 0.0, -2.0)))
    assert isinstance(result, Refused)


@tdd_red
def test_reachable_target_round_trips_through_fk():
    """
    Return 7 joints within limits whose forward kinematics hits the target (1 mm, 0.06 deg).

    Requirement: FR-3.
    """
    backend = make_backend()
    target, axis = (0.45, 0.10, 0.30), (0.0, 0.0, -1.0)
    result = backend.solve(IkRequest(target, axis))
    assert result.ok and len(result.value) == 7
    assert all(lo <= q <= hi for q, lo, hi in zip(result.value, LOWER, UPPER))
    position, tool_axis = backend.forward_kinematics(result.value)
    assert math.dist(position, target) <= 0.001
    assert math.acos(min(1.0, sum(a * b for a, b in zip(tool_axis, axis)))) <= 1e-3


@tdd_red
def test_forward_kinematics_rejects_wrong_length():
    """
    Raise ValueError for a joint vector with 6 entries.

    Requirement: FR-3.
    """
    with pytest.raises(ValueError):
        make_backend().forward_kinematics([0.0] * 6)


def test_numeric_backend_name():
    """
    Report the backend name used in logs (implemented property, no xfail).

    Requirement: FR-6 (backend selection, MoveIt vs numeric).
    """
    assert make_backend().name == 'numeric'
