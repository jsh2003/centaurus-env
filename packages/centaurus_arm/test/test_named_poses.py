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
L1 TDD tests for centaurus_arm.core.named_poses (SD5.2, SR-6, VR-1).

xfail(raises=NotImplementedError, strict=True) until implemented (see test_limits.py docstring).

Owner role: arm motion layer (Lartey) (module under test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_arm.core.named_poses.
Units and frames: joint angles [rad].
Deliberately NOT done here: no ROS (L1), no implementation (tests only).
"""

import math

from centaurus_arm.core.named_poses import load_named_poses, NamedPose, select_pose
from centaurus_arm.core.result import Ok, Refused
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.2: named poses not implemented')


@tdd_red
def test_loads_valid_poses(raw_poses):
    """
    Build one NamedPose per entry with float tuples.

    Requirement: SR-6, VR-1.
    """
    poses = load_named_poses(raw_poses)
    assert set(poses) == {'transport', 'home'}
    assert poses['transport'] == NamedPose('transport', tuple(raw_poses['transport']))


@tdd_red
def test_missing_transport_pose_raises(raw_poses):
    """Raise ValueError naming 'transport' when the SR-6 pose is missing."""
    del raw_poses['transport']
    with pytest.raises(ValueError, match='transport'):
        load_named_poses(raw_poses)


@tdd_red
def test_wrong_joint_count_raises(raw_poses):
    """
    Raise ValueError naming the pose that has 6 instead of 7 joints.

    Requirement: SR-6, VR-1.
    """
    raw_poses['home'] = [0.0] * 6
    with pytest.raises(ValueError, match='home'):
        load_named_poses(raw_poses)


@tdd_red
def test_non_finite_value_raises(raw_poses):
    """
    Raise ValueError for NaN in a pose.

    Requirement: SR-6, VR-1.
    """
    raw_poses['home'][2] = math.nan
    with pytest.raises(ValueError):
        load_named_poses(raw_poses)


@tdd_red
def test_select_known_pose(raw_poses):
    """
    Select a known, verified pose.

    Requirement: SR-6, VR-1.
    """
    poses = load_named_poses(raw_poses)
    assert select_pose(poses, 'home', poses_verified=True) == Ok(poses['home'])


@tdd_red
def test_unknown_pose_refused_with_known_names(raw_poses):
    """
    Refuse an unknown name and list the known names in the reason.

    Requirement: SR-6, VR-1.
    """
    result = select_pose(load_named_poses(raw_poses), 'wave', poses_verified=True)
    assert isinstance(result, Refused)
    assert 'wave' in result.reason and 'transport' in result.reason


@tdd_red
def test_unverified_poses_refused(raw_poses):
    """Refuse every pose while arm.named_poses_verified is false (VR-1)."""
    result = select_pose(load_named_poses(raw_poses), 'transport', poses_verified=False)
    assert isinstance(result, Refused) and 'VR-1' in result.reason
