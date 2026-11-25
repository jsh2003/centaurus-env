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
Tests of the first combined motion: overlay test_short_reach.yaml and its target (D7, FR-3, SR-6).

The guide docs/2026-11-25_first_combined_motion.md sends ONE ExecuteTask target with the overlay
test_overlay:=short_reach. These tests keep the promises of that guide: the overlay changes only
the stand-off, the base goal on R100-0135 is 0.40 m straight ahead without rotation, and for every
base stop the controller accepts (within 10 cm / 5 deg of the goal, or up to 5 cm beyond it) the
numeric IK from the transport posture stays on the folded branch close to transport.

Owner role: arm and base layers (Lartey), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: config/*.yaml, launch/centaurus.launch.py,
    centaurus_coordinator.core.target_splitter, centaurus_arm.core (kinematics, IK).
Units and frames: m, rad / deg; target in the task frame, arm targets in the arm base frame.
Deliberately NOT done here: no collision model (FR-6, MoveIt is not running on the robot), no ROS.
"""

import itertools
import math
from pathlib import Path

from centaurus_arm.core.ik_backend import IkRequest, NumericIkBackend
from centaurus_arm.core.kinematics import gen3_chain
from centaurus_coordinator.core.target_splitter import (compute_base_goal, SplitterConfig,
                                                        target_in_arm_base_frame, TaskTarget)
from centaurus_coordinator.core.task_frame import Pose2D
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import get_launch_description_from_python_launch_file
import numpy as np
import pytest
from rclpy.parameter import parameter_dict_from_yaml_file
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'

# The target of the guide (task frame, ADR-013): flange 0.865 m ahead of base_link at the start,
# 0.619 m above the floor, tool axis straight down.
TARGET = TaskTarget((0.865, 0.0, 0.619), (0.0, 0.0, -1.0))
MAX_JOINT_CHANGE_DEG = 45.0  # largest allowed change of any joint from transport for this test


def keys(name: str) -> set:
    """Return the dotted parameter names of one parameter file (loaded as ROS 2 parameters)."""
    return set(parameter_dict_from_yaml_file(str(CONFIG / name), use_wildcard=True))


def plain(name: str) -> dict:
    """Load one parameter file with PyYAML (keeps .inf lists as floats)."""
    return yaml.safe_load((CONFIG / name).read_text())['/**']['ros__parameters']


def real_config(standoff_m: float) -> SplitterConfig:
    """Return the splitter geometry of R100-0135 (common.yaml + real.yaml) with a stand-off."""
    common, real = plain('common.yaml')['splitter'], plain('real.yaml')['splitter']
    return SplitterConfig(standoff_m=standoff_m, arm_base_x_m=real['arm_base_x_m'],
                          arm_base_y_m=real['arm_base_y_m'],
                          arm_base_height_m=real['ridgeback_top_height_m'] + common['t_mount_m'],
                          reach_m=common['reach_m'], z_min_m=common['z_min_m'],
                          z_max_m=common['z_max_m'])


def overlay_standoff() -> float:
    """Return splitter.standoff_m of the overlay."""
    return float(plain('test_short_reach.yaml')['splitter']['standoff_m'])


def test_overlay_changes_only_the_standoff():
    """Change nothing but splitter.standoff_m: no limit, topic or tolerance (SR-3)."""
    assert keys('test_short_reach.yaml') == {'splitter.standoff_m'}
    assert overlay_standoff() == pytest.approx(0.25)
    assert overlay_standoff() < plain('common.yaml')['splitter']['standoff_m']


def test_base_goal_is_0_40_m_straight_ahead_on_r100_0135():
    """Split the guide's target into a base goal 0.40 m ahead, no sideways move, no turn (FR-3)."""
    goal = compute_base_goal(TARGET, Pose2D(0.0, 0.0, 0.0), real_config(overlay_standoff()))
    assert goal.ok, goal
    assert goal.value.x == pytest.approx(0.40)
    assert goal.value.y == pytest.approx(0.0)
    assert goal.value.yaw == pytest.approx(0.0)


def _base_stops():
    """Yield base stop poses (x, y, yaw) the controller may report: 10 cm / 5 deg, 5 cm beyond."""
    for x, y, yaw_deg in itertools.product(np.linspace(0.28, 0.45, 9), np.linspace(-0.1, 0.1, 5),
                                           np.linspace(-5.0, 5.0, 5)):
        if x <= 0.40 and math.hypot(0.40 - x, y) > 0.10 + 1e-9:
            continue  # the controller would still be driving
        yield Pose2D(float(x), float(y), math.radians(yaw_deg))


def test_arm_stays_folded_near_transport_for_every_accepted_base_stop():
    """
    Solve the arm goal from transport for every accepted stop; no joint changes more than 45 deg.

    The arm goal is recomputed from the measured stop pose (FR-7), so the arm target moves with
    the stop error. The numeric IK (ik_backend numeric on R100-0135) must not jump to another
    branch of the 7-DOF arm for any of them (SR-6: no surprising arm motion over the platform).
    """
    arm = plain('common.yaml')['arm']
    lower = [math.radians(v) for v in arm['soft_joint_lower_deg']]
    upper = [math.radians(v) for v in arm['soft_joint_upper_deg']]
    transport = np.array(plain('named_poses.yaml')['arm']['named_poses']['transport'])
    chain = gen3_chain('arm_0_')
    ik = NumericIkBackend(arm['reach_m'], lower, upper, chain=chain)
    ik.set_half_turn_margin(arm['half_turn_margin_rad'])
    config = real_config(overlay_standoff())
    for stop in _base_stops():
        position, axis = target_in_arm_base_frame(TARGET, stop, config)
        solved = ik.solve(IkRequest(position, axis, tuple(transport)))
        assert solved.ok, (stop, solved)
        change_deg = np.degrees(np.abs(np.array(solved.value) - transport))
        assert change_deg.max() <= MAX_JOINT_CHANGE_DEG, (stop, np.round(change_deg, 1))
        # flange stays above the arm base (tool axis down, nothing reaches towards the plate)
        assert chain.tip_pose(solved.value)[2, 3] > 0.25


def test_launch_declares_the_test_overlay_default_none():
    """Declare test_overlay (none | short_reach), default none: normal runs are unchanged."""
    description = get_launch_description_from_python_launch_file(
        str(PKG / 'launch' / 'centaurus.launch.py'))
    arguments = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    assert arguments['test_overlay'].choices == ['none', 'short_reach']
    assert arguments['test_overlay'].default_value[0].text == 'none'
