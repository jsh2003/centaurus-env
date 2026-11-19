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
L1 tests for centaurus_arm.core.joint_path (SD5.2, SR-6, ADR-011).

The expected values reproduce the sim measurement of 18 Nov 2026 (JointTrajectoryController 4.42,
J3 continuous): +3.0 -> -3.0 ended at +3.283, then -> 0 ended at +6.282.

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.joint_path.
Units and frames: radians, joint order joint_1 .. joint_7.
Deliberately NOT done here: no ROS, no collision check.
"""

import math

from centaurus_arm.core.joint_path import (continuous_mask, effective_goal, half_turn_problem,
                                           interpolate, wrap_angle)
import pytest


INF = math.inf
LOWER = [-INF, -2.41, -INF, -2.66, -INF, -2.23, -INF]  # Gen3 URDF (Clearpath, sim)
UPPER = [INF, 2.41, INF, 2.66, INF, 2.23, INF]
CONT = continuous_mask(LOWER, UPPER)
MARGIN = 0.1


def j3(value: float) -> list[float]:
    """Return a joint vector with only joint 3 set."""
    return [0.0, 0.0, value, 0.0, 0.0, 0.0, 0.0]


def test_gen3_continuous_joints_are_1_3_5_7():
    """Mark joints 1, 3, 5 and 7 as continuous, the others as limited."""
    assert CONT == (True, False, True, False, True, False, True)


def test_short_way_across_pi_as_measured_in_sim():
    """Reach -3.0 from +3.0 via +pi (+3.283), the 0.28 rad short way (sim 18 Nov)."""
    assert effective_goal(j3(2.999), j3(-3.0), CONT)[2] == pytest.approx(3.2822, abs=1e-3)


def test_accumulated_state_goes_to_the_nearest_equivalent_of_zero():
    """From +3.283 a goal of 0 ends at +2 pi, the short way (sim 18 Nov: +6.282)."""
    assert effective_goal(j3(3.283), j3(0.0), CONT)[2] == pytest.approx(2 * math.pi, abs=1e-3)


def test_retract_from_the_real_arm_start_is_a_small_move():
    """Real arm 13 Nov: J3 -3.1197 to Retract +3.1416 turns only 0.022 rad, no full turn."""
    start = [-0.0969, -0.4203, -3.1197, -2.6514, 0.0008, -0.7749, 1.5703]
    retract = [0.0, -0.3491, 3.1416, -2.5482, 0.0, -0.8727, 1.5708]
    end = effective_goal(start, retract, CONT)
    assert abs(end[2] - start[2]) == pytest.approx(0.0219, abs=1e-3)
    assert half_turn_problem(start, retract, CONT, MARGIN) is None


def test_limited_joints_are_not_wrapped():
    """Keep limited joints on the commanded value (joint 4: -2.6 to +2.6 is a 5.2 rad move)."""
    start = [0.0, 0.0, 0.0, -2.6, 0.0, 0.0, 0.0]
    goal = [0.0, 0.0, 0.0, 2.6, 0.0, 0.0, 0.0]
    assert effective_goal(start, goal, CONT)[3] == 2.6


def test_half_turn_refused_with_reason():
    """Refuse a continuous joint turning within the margin of pi (direction undetermined)."""
    reason = half_turn_problem(j3(0.0), j3(3.10), CONT, MARGIN)
    assert reason is not None and 'joint 3' in reason and 'ADR-011' in reason


def test_turn_just_below_the_margin_allowed():
    """Allow a turn of pi - margin - 0.01 rad."""
    assert half_turn_problem(j3(0.0), j3(math.pi - MARGIN - 0.01), CONT, MARGIN) is None


def test_half_turn_of_limited_joint_is_not_this_rule():
    """Leave limited joints to the limit check (joint 2 from -1.6 to +1.6 is fine here)."""
    start = [0.0, -1.6, 0.0, 0.0, 0.0, 0.0, 0.0]
    goal = [0.0, 1.6, 0.0, 0.0, 0.0, 0.0, 0.0]
    assert half_turn_problem(start, goal, CONT, MARGIN) is None


def test_interpolation_follows_the_controller_path():
    """Sample the short way, never passing through 0 for +3.0 -> -3.0."""
    samples = interpolate(j3(3.0), j3(-3.0), CONT, steps=10)
    assert len(samples) == 11
    assert samples[0][2] == 3.0 and samples[-1][2] == pytest.approx(2 * math.pi - 3.0)
    assert all(s[2] >= 3.0 for s in samples)


def test_wrap_angle_range():
    """Map to (-pi, pi], with -pi mapped to +pi."""
    assert wrap_angle(-math.pi) == math.pi
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


@pytest.mark.parametrize('call', [
    lambda: continuous_mask([-INF, 0.0], [INF]),
    lambda: continuous_mask([-INF], [1.0]),
    lambda: effective_goal([0.0] * 7, [0.0] * 6, CONT),
    lambda: half_turn_problem(j3(0.0), j3(1.0), CONT, 0.0),
    lambda: interpolate(j3(0.0), j3(1.0), CONT, steps=0),
])
def test_invalid_input_refused(call):
    """Refuse mismatched lengths, half-infinite limits, a zero margin and zero steps."""
    with pytest.raises(ValueError):
        call()
