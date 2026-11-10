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
L1 TDD tests for centaurus_coordinator.core.task_frame (SD5.4).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.task_frame.
Units and frames: m, rad; odometry frame and task frame.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

import math

from centaurus_coordinator.core.task_frame import (fix_task_frame, odom_to_task, Pose2D,
                                                   task_to_odom)
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.4: task frame not implemented')


@tdd_red
def test_origin_is_front_tip_of_start_pose():
    """
    Put the origin 0.5 m ahead of a base at (1, 2) facing +y, with the base heading.

    Requirement: FR-3, FR-7 (task frame, CLAUDE.md §6).
    """
    frame = fix_task_frame(Pose2D(1.0, 2.0, math.pi / 2), 0.5)
    assert (frame.origin.x, frame.origin.y) == pytest.approx((1.0, 2.5))
    assert frame.origin.yaw == pytest.approx(math.pi / 2)


@tdd_red
def test_start_base_pose_in_task_frame_is_behind_origin():
    """
    See the start base pose at x = -offset, y = 0, yaw = 0 in the task frame.

    Requirement: FR-3, FR-7 (task frame, CLAUDE.md §6).
    """
    start = Pose2D(3.0, -1.0, 2.5)
    frame = fix_task_frame(start, 0.5)
    got = odom_to_task(start, frame)
    assert (got.x, got.y, got.yaw) == pytest.approx((-0.5, 0.0, 0.0), abs=1e-12)


@tdd_red
def test_round_trip_and_yaw_wrap():
    """
    Round-trip odom -> task -> odom; yaw stays wrapped to (-pi, pi].

    Requirement: FR-3, FR-7 (task frame, CLAUDE.md §6).
    """
    frame = fix_task_frame(Pose2D(0.0, 0.0, 3.0), 0.4)
    pose = Pose2D(1.0, 1.0, -3.0)
    in_task = odom_to_task(pose, frame)
    assert -math.pi < in_task.yaw <= math.pi
    back = task_to_odom(in_task, frame)
    assert (back.x, back.y) == pytest.approx((1.0, 1.0))
    assert math.cos(back.yaw - pose.yaw) == pytest.approx(1.0)


@tdd_red
def test_negative_offset_raises():
    """
    Raise ValueError for a negative front-tip offset.

    Requirement: FR-3, FR-7 (task frame, CLAUDE.md §6).
    """
    with pytest.raises(ValueError):
        fix_task_frame(Pose2D(0.0, 0.0, 0.0), -0.1)
