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
L1 TDD tests for centaurus_base.core.controller (SD5.3, FR-4, SR-3).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).

Called by: pytest (colcon test). Calls: centaurus_base.core.controller.
Units and frames: m, rad (world frame), commands in m/s, rad/s (body frame).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

import math

from centaurus_base.core.controller import compute_command, saturate_linear
from centaurus_base.core.geometry import Pose2D
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: controller not implemented')


@tdd_red
def test_saturation_keeps_direction_and_norm():
    """Scale a diagonal command to norm 0.1 m/s and keep its direction (SR-3)."""
    vx, vy = saturate_linear(1.0, 1.0, 0.1)
    assert math.hypot(vx, vy) == pytest.approx(0.1)
    assert vx == pytest.approx(vy)


@tdd_red
def test_small_command_unchanged():
    """
    Leave a command below the limit unchanged.

    Requirement: FR-4, SR-3.
    """
    assert saturate_linear(0.03, -0.04, 0.1) == pytest.approx((0.03, -0.04))


@tdd_red
def test_far_goal_drives_at_limit(gains, limits):
    """
    Drive at exactly 0.1 m/s towards a far goal straight ahead.

    Requirement: FR-4, SR-3.
    """
    cmd = compute_command(Pose2D(0.0, 0.0, 0.0), Pose2D(5.0, 0.0, 0.0), gains, limits)
    assert cmd.vx == pytest.approx(0.1) and cmd.vy == pytest.approx(0.0) and cmd.wz == 0.0


@tdd_red
def test_near_goal_is_proportional(gains, limits):
    """
    Command K_p * error when the error is small (no saturation).

    Requirement: FR-4, SR-3.
    """
    cmd = compute_command(Pose2D(0.0, 0.0, 0.0), Pose2D(0.1, -0.04, 0.0), gains, limits)
    assert (cmd.vx, cmd.vy) == pytest.approx((0.05, -0.02))


@tdd_red
def test_command_is_in_body_frame(gains, limits):
    """
    Command -y (drive right) when the goal is world +x and the robot faces +y.

    Requirement: FR-4, SR-3.
    """
    cmd = compute_command(Pose2D(0.0, 0.0, math.pi / 2), Pose2D(0.1, 0.0, math.pi / 2),
                          gains, limits)
    assert cmd.vx == pytest.approx(0.0, abs=1e-12) and cmd.vy == pytest.approx(-0.05)


@tdd_red
def test_turn_takes_short_way_and_saturates(gains, limits):
    """
    Turn clockwise (negative) from yaw 3.0 to goal yaw -3.0 and limit to 0.1 rad/s.

    Requirement: FR-4, SR-3.
    """
    cmd = compute_command(Pose2D(0.0, 0.0, 3.0), Pose2D(0.0, 0.0, -3.0), gains, limits)
    assert cmd.wz == pytest.approx(0.5 * (2 * math.pi - 6.0))
    cmd = compute_command(Pose2D(0.0, 0.0, 0.0), Pose2D(0.0, 0.0, 2.0), gains, limits)
    assert cmd.wz == pytest.approx(0.1)


@tdd_red
def test_zero_command_at_goal(gains, limits):
    """
    Command zero when the pose equals the goal.

    Requirement: FR-4, SR-3.
    """
    cmd = compute_command(Pose2D(1.0, 2.0, 0.3), Pose2D(1.0, 2.0, 0.3), gains, limits)
    assert cmd.is_zero()
