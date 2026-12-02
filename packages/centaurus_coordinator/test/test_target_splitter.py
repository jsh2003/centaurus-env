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
L1 TDD tests for centaurus_coordinator.core.target_splitter (SD5.4, FR-3, FR-7).

TDD: written before the implementation (red); the xfail markers were removed once
the target splitter was implemented (green, 18 Nov 2026).
Edge cases: height band boundaries, reach limit, degenerate approach direction, measured stop pose.

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.target_splitter.
Units and frames: m, rad, deg; task frame and arm base frame.
Deliberately NOT done here: no ROS (L1).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

import math

from centaurus_coordinator.core.result import Ok, Refused
from centaurus_coordinator.core.target_splitter import (approach_direction, arm_base_to_task,
                                                        base_only_target, BaseOnlyTarget,
                                                        check_reachability, compute_base_goal,
                                                        end_effector_error, SplitterConfig,
                                                        target_in_arm_base_frame, TaskTarget,
                                                        tool_axis_angles_deg)
from centaurus_coordinator.core.task_frame import Pose2D
import pytest

DOWN = (0.0, 0.0, -1.0)
START = Pose2D(-0.5, 0.0, 0.0)  # an arbitrary base pose in the task frame (not the task start)


def test_unreachable_target_refused_with_reason(splitter_config):
    """Refuse targets above the height band or beyond the reach, naming the numbers (FR-3)."""
    too_high = check_reachability(TaskTarget((2.0, 0.0, 1.60), DOWN), splitter_config)
    assert isinstance(too_high, Refused)
    assert '1.60' in too_high.reason and '1.10' in too_high.reason and 'FR-3' in too_high.reason
    too_low = check_reachability(TaskTarget((2.0, 0.0, 0.10), DOWN), splitter_config)
    assert isinstance(too_low, Refused) and '0.10' in too_low.reason
    goal = compute_base_goal(TaskTarget((2.0, 0.0, 1.60), DOWN), START, splitter_config)
    assert isinstance(goal, Refused) and goal.reason == too_high.reason


def test_height_band_boundaries_inclusive(splitter_config):
    """
    Accept targets exactly on z_min and z_max.

    Requirement: FR-3.
    """
    for z in (0.20, 1.10):
        target = TaskTarget((2.0, 0.0, z), DOWN)
        assert check_reachability(target, splitter_config) == Ok(target)


def test_reach_limit_refused(splitter_config):
    """
    Refuse a configuration where stand-off and height exceed the 0.902 m reach.

    Requirement: FR-3.
    """
    far = splitter_config.__class__(**{**splitter_config.__dict__, 'standoff_m': 0.89})
    result = check_reachability(TaskTarget((2.0, 0.0, 1.0), DOWN), far)
    assert isinstance(result, Refused) and 'reach' in result.reason


def test_non_unit_tool_axis_refused(splitter_config):
    """
    Refuse a tool axis that is not a unit vector.

    Requirement: FR-3.
    """
    assert isinstance(check_reachability(TaskTarget((2.0, 0.0, 0.5), (0.0, 0.0, -2.0)),
                                         splitter_config), Refused)


def test_base_goal_straight_ahead(splitter_config):
    """
    Stop d = 0.5 m before a target straight ahead, facing it (theta_B = 0).

    Requirement: FR-3.
    """
    goal = compute_base_goal(TaskTarget((2.0, 0.0, 0.5), DOWN), START, splitter_config)
    assert goal.ok
    assert (goal.value.x, goal.value.y, goal.value.yaw) == pytest.approx((1.5, 0.0, 0.0))


def test_base_goal_diagonal_with_arm_offset(splitter_config):
    """
    Face the target and subtract the rotated arm-base offset on the plate.

    Requirement: FR-3.
    """
    config = splitter_config.__class__(**{**splitter_config.__dict__, 'arm_base_x_m': 0.2})
    target = TaskTarget((-0.5 + 1.0, 1.0, 0.5), DOWN)
    goal = compute_base_goal(target, START, config)
    theta = math.pi / 4
    expected_x = target.position_m[0] - (0.5 + 0.2) * math.cos(theta)
    expected_y = target.position_m[1] - (0.5 + 0.2) * math.sin(theta)
    assert (goal.value.x, goal.value.y, goal.value.yaw) == pytest.approx(
        (expected_x, expected_y, theta))


def test_degenerate_approach_refused():
    """
    Refuse a target directly above the base start position (direction undefined).

    Requirement: FR-3.
    """
    result = approach_direction(START, TaskTarget((-0.5, 0.0, 0.5), DOWN))
    assert isinstance(result, Refused)


def test_arm_target_uses_measured_stop_pose(splitter_config):
    """Recompute the arm target from where the base ACTUALLY stopped (FR-7)."""
    target = TaskTarget((2.0, 0.0, 0.5), DOWN)
    planned = target_in_arm_base_frame(target, Pose2D(1.5, 0.0, 0.0), splitter_config)
    assert planned[0] == pytest.approx((0.5, 0.0, 0.1))
    measured = target_in_arm_base_frame(target, Pose2D(1.47, 0.04, 0.0), splitter_config)
    assert measured[0] == pytest.approx((0.53, -0.04, 0.1))
    assert measured[1] == pytest.approx(DOWN)


def test_arm_target_rotates_with_base_heading(splitter_config):
    """
    Express the target in the arm base frame of a base that stopped facing +y.

    Requirement: FR-7.
    """
    target = TaskTarget((0.0, 1.0, 0.4), (1.0, 0.0, 0.0))
    position, axis = target_in_arm_base_frame(target, Pose2D(0.0, 0.5, math.pi / 2),
                                              splitter_config)
    assert position == pytest.approx((0.5, 0.0, 0.0), abs=1e-12)
    assert axis == pytest.approx((0.0, -1.0, 0.0), abs=1e-12)


def test_end_effector_error_estimate():
    """
    Report position error in metres and tool-axis error in degrees.

    Requirement: VR-2 (logged self-estimate).
    """
    target = TaskTarget((1.0, 0.0, 0.5), DOWN)
    tilted = (math.sin(math.radians(4.0)), 0.0, -math.cos(math.radians(4.0)))
    error_m, error_deg = end_effector_error((1.03, 0.04, 0.5), tilted, target)
    assert error_m == pytest.approx(0.05)
    assert error_deg == pytest.approx(4.0)


def test_nan_target_refused(splitter_config):
    """
    Refuse a target with NaN height, NaN x / y or a NaN tool axis (never silently accepted).

    Requirement: FR-3.
    """
    nan = float('nan')
    assert isinstance(check_reachability(TaskTarget((2.0, 0.0, nan), DOWN), splitter_config),
                      Refused)
    assert isinstance(check_reachability(TaskTarget((2.0, 0.0, 0.5), (0.0, 0.0, nan)),
                                         splitter_config), Refused)
    assert isinstance(compute_base_goal(TaskTarget((nan, 0.0, 0.5), DOWN), START,
                                        splitter_config), Refused)


def test_arm_base_to_task_inverts_target_in_arm_base_frame():
    """
    Map a pose to the arm base frame and back unchanged, with yaw and an arm offset.

    Requirement: FR-7 (same measured stop pose both ways), logged error estimate (ExecuteTask).
    """
    config = SplitterConfig(standoff_m=0.5, arm_base_x_m=0.21, arm_base_y_m=-0.05,
                            arm_base_height_m=0.40, reach_m=0.902, z_min_m=0.20, z_max_m=1.10)
    stop = Pose2D(1.3, -0.4, 0.7)
    axis = (0.6, 0.0, -0.8)
    target = TaskTarget((2.0, 0.3, 0.5), axis)
    position_arm, axis_arm = target_in_arm_base_frame(target, stop, config)
    position, axis_back = arm_base_to_task(position_arm, axis_arm, stop, config)
    assert position == pytest.approx(target.position_m)
    assert axis_back == pytest.approx(axis)


def test_tool_axis_angles():
    """Return heading and tilt to the XY plane; heading undefined (NaN) for a vertical axis."""
    assert tool_axis_angles_deg((0.0, 1.0, 0.0)) == pytest.approx((90.0, 0.0))
    heading, tilt = tool_axis_angles_deg((0.0, 0.0, -2.0))
    assert math.isnan(heading) and tilt == pytest.approx(-90.0)
    assert tool_axis_angles_deg((1.0, 0.0, -1.0)) == pytest.approx((0.0, -45.0))


def _yaw_quaternion(yaw):
    """Return (x, y, z, w) of a rotation by yaw about z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


@pytest.mark.parametrize('yaw', [0.0, 0.7, -2.5, math.pi])
def test_base_only_target_takes_position_and_heading(yaw):
    """
    Convert a floor pose with a heading quaternion into a BaseOnlyTarget, no splitting.

    Requirement: ADR-015 (base-only task).
    """
    parsed = base_only_target((1.2, -0.4, 0.0), _yaw_quaternion(yaw))
    assert isinstance(parsed, Ok) and isinstance(parsed.value, BaseOnlyTarget)
    pose = parsed.value.pose
    assert (pose.x, pose.y) == pytest.approx((1.2, -0.4))
    assert math.remainder(pose.yaw - yaw, 2.0 * math.pi) == pytest.approx(0.0, abs=1e-9)


def test_base_only_target_above_the_floor_refused():
    """
    Refuse a base_only target with a height, e.g. an end-effector target sent by mistake.

    Requirement: ADR-015, FR-3 (refuse with a reason).
    """
    refused = base_only_target((1.2, 0.0, 0.5), _yaw_quaternion(0.0))
    assert isinstance(refused, Refused) and '0.50' in refused.reason
    assert 'floor' in refused.reason


def test_base_only_target_with_tilted_orientation_refused():
    """
    Refuse a tilted quaternion (here the 'tool axis down' of a full task) as a base heading.

    Requirement: ADR-015, FR-3 (refuse with a reason).
    """
    refused = base_only_target((1.2, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    assert isinstance(refused, Refused) and 'tilted' in refused.reason


def test_base_only_target_not_finite_refused():
    """Refuse NaN in the position (never drive to an undefined goal). Requirement: ADR-015."""
    refused = base_only_target((math.nan, 0.0, 0.0), _yaw_quaternion(0.0))
    assert isinstance(refused, Refused)
