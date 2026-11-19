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
L1 tests for centaurus_arm.core.tool_axis (SD5.2, FR-3).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.tool_axis.
Units and frames: unit vectors, quaternions (x, y, z, w), angles [rad] / [deg].
Deliberately NOT done here: no ROS, no IK (the quaternions are checked geometrically).
"""

import math

from centaurus_arm.core.tool_axis import (angle_between_deg, normalised, quaternion_for_tool_axis,
                                          roll_candidates, z_axis)
import pytest


AXES = [(0.0, 0.0, 1.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0),
        (1.0, 1.0, -1.0), (-0.3, 0.2, 0.9), (0.0, 1e-7, -1.0)]


@pytest.mark.parametrize('axis', AXES)
@pytest.mark.parametrize('roll', [0.0, 0.7, math.pi, -2.5])
def test_quaternion_z_axis_is_tool_axis(axis, roll):
    """Keep the tool axis exactly, whatever the roll (FR-3, 5 deg acceptance)."""
    q = quaternion_for_tool_axis(axis, roll)
    assert math.isclose(sum(c * c for c in q), 1.0, abs_tol=1e-12)
    assert angle_between_deg(z_axis(q), axis) < 1e-6


def test_roll_turns_about_the_tool_axis():
    """Different rolls give different orientations with the same tool axis (joint 7 free)."""
    q0 = quaternion_for_tool_axis((1.0, 0.0, 0.0), 0.0)
    q1 = quaternion_for_tool_axis((1.0, 0.0, 0.0), math.pi / 2)
    assert abs(sum(a * b for a, b in zip(q0, q1))) == pytest.approx(math.cos(math.pi / 4))


def test_identity_for_upward_axis_without_roll():
    """Return the identity for the tip pointing straight up (all-zero Gen3 pose)."""
    assert quaternion_for_tool_axis((0.0, 0.0, 2.0)) == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_roll_candidates_cover_one_turn():
    """Return evenly spaced angles from 0, without repeating 2 pi."""
    assert roll_candidates(1) == (0.0,)
    rolls = roll_candidates(8)
    assert len(rolls) == 8 and rolls[0] == 0.0
    assert rolls[1] == pytest.approx(math.pi / 4) and rolls[-1] < 2 * math.pi


@pytest.mark.parametrize('bad', [0, -3])
def test_roll_candidates_refuse_non_positive_count(bad):
    """Refuse a count below 1."""
    with pytest.raises(ValueError):
        roll_candidates(bad)


@pytest.mark.parametrize('bad', [(0.0, 0.0, 0.0), (1.0, 0.0)])
def test_invalid_axis_refused(bad):
    """Refuse a zero or 2-component axis instead of guessing a direction."""
    with pytest.raises(ValueError):
        normalised(bad)
