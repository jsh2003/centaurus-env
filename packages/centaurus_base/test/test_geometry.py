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
L1 TDD tests for centaurus_base.core.geometry (SD5.3).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).
Edge cases: angle wrap at +-pi (half-open interval), errors across +-pi.

Called by: pytest (colcon test). Calls: centaurus_base.core.geometry.
Units and frames: m, rad; world frame vs body frame.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

import math

from centaurus_base.core.geometry import (body_to_world, Pose2D, pose_error, world_to_body,
                                          wrap_angle, yaw_from_quaternion)
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: geometry not implemented')


@tdd_red
@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (math.pi, math.pi), (-math.pi, math.pi), (3 * math.pi, math.pi),
    (-3 * math.pi / 2, math.pi / 2), (2 * math.pi + 0.1, 0.1), (-0.1, -0.1)])
def test_wrap_angle_half_open_interval(angle, expected):
    """
    Wrap into (-pi, pi]: -pi maps to +pi, multiples of 2 pi are removed.

    Requirement: FR-4.
    """
    assert wrap_angle(angle) == pytest.approx(expected)
    assert -math.pi < wrap_angle(angle) <= math.pi


@tdd_red
def test_world_to_body_rotates_by_minus_yaw():
    """
    See a world +x vector as -y (to the right) when the robot faces +y (yaw 90 deg).

    Requirement: FR-4.
    """
    forward, left = world_to_body(1.0, 0.0, math.pi / 2)
    assert (forward, left) == pytest.approx((0.0, -1.0), abs=1e-12)


@tdd_red
def test_body_to_world_inverts_world_to_body():
    """
    Round-trip a vector through both rotations.

    Requirement: FR-4.
    """
    fx, fy = world_to_body(0.3, -0.7, 2.0)
    assert body_to_world(fx, fy, 2.0) == pytest.approx((0.3, -0.7))


@tdd_red
def test_pose_error_takes_short_way_across_pi():
    """
    Report about -0.083 rad (not +6.2) from yaw -3.1 to goal yaw 3.1.

    Requirement: FR-4.
    """
    _, _, e_yaw = pose_error(Pose2D(0.0, 0.0, -3.1), Pose2D(0.0, 0.0, 3.1))
    assert e_yaw == pytest.approx(3.1 - (-3.1) - 2 * math.pi)


@tdd_red
def test_pose_error_in_body_frame():
    """
    Express the position error in the robot frame (goal 1 m ahead of a robot facing -x).

    Requirement: FR-4.
    """
    ex, ey, _ = pose_error(Pose2D(0.0, 0.0, math.pi), Pose2D(-1.0, 0.0, math.pi))
    assert (ex, ey) == pytest.approx((1.0, 0.0), abs=1e-12)


@tdd_red
def test_yaw_from_quaternion():
    """
    Extract yaw from a pure z rotation, including the +-pi case.

    Requirement: FR-4.
    """
    assert yaw_from_quaternion(0.0, 0.0, math.sin(0.4), math.cos(0.4)) == pytest.approx(0.8)
    assert abs(yaw_from_quaternion(0.0, 0.0, 1.0, 0.0)) == pytest.approx(math.pi)
