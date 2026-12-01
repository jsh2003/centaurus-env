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
"""Tests of the arm-pose guard of the session script (runbook 5.4, SR-6); pure Python, no ROS."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import arm_pose  # noqa: E402

TRANSPORT = (0.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0)
HOME = (0.0, 15.0, 180.0, -130.0, 0.0, 55.0, 90.0)
PARK_TECH = (-0.0, -84.3, -178.8, 93.4, 0.0, 92.4, 90.0)       # 27 / 30 Nov
PARK_MIRROR = (179.0, 83.0, 180.0, -93.4, 0.0, -92.4, 90.0)    # runbook 8.1
AFTER_TASK = (0.1, 47.4, 180.0, -65.7, 0.0, -66.9, 0.1)        # sim, after task 1.3 / 0 / 0.6
OUT_OF_LIMIT = (0.0, -15.6, -167.6, -153.5, 0.6, -37.5, 78.5)  # 25 Nov, J4 beyond 145


@pytest.mark.parametrize('joints, expected', [
    (TRANSPORT, 'transport'), (HOME, 'home'), (PARK_TECH, 'park'), (PARK_MIRROR, 'park'),
    (AFTER_TASK, 'other'), (OUT_OF_LIMIT, 'out_of_limits'),
    ((0.0, -19.9, -178.8, -144.4, 0.1, -49.4, 90.1), 'transport'),  # measured 25 Nov, J3 wrapped
    ((359.0, -20.0, -180.0, -144.0, 0.0, -50.0, 450.0), 'transport'),  # continuous joints mod 360
])
def test_classify(joints, expected):
    """Recognise the named poses, both park forms and anything else."""
    assert arm_pose.classify(joints) == expected


def test_park_blocks_everything_but_the_park_steps():
    """From park only the park steps may run: arm, base and task are refused with a reason."""
    for pose in (PARK_TECH, PARK_MIRROR):
        for command in ('arm', 'base', 'task'):
            ok, reason = arm_pose.allowed(command, pose)
            assert not ok and 'park' in reason
        assert arm_pose.allowed('park', pose)[0]


def test_named_pose_only_from_transport_or_home():
    """A named pose is refused from an unknown pose (runbook 5.4)."""
    assert arm_pose.allowed('arm', TRANSPORT)[0]
    assert arm_pose.allowed('arm', HOME)[0]
    for pose in (AFTER_TASK, OUT_OF_LIMIT):
        ok, reason = arm_pose.allowed('arm', pose)
        assert not ok and '5.4' in reason


def test_out_of_limits_blocks_everything_but_the_park_steps():
    """J4 beyond 145 deg (25 Nov) is a STOP for every arm or base command (runbook 5.4)."""
    assert arm_pose.classify(OUT_OF_LIMIT) == 'out_of_limits'
    for command in ('arm', 'base', 'task'):
        ok, reason = arm_pose.allowed(command, OUT_OF_LIMIT)
        assert not ok and 'limit' in reason


def test_base_and_task_only_from_transport():
    """The base and a task need the transport posture (SR-6)."""
    assert arm_pose.allowed('base', TRANSPORT)[0] and arm_pose.allowed('task', TRANSPORT)[0]
    for command in ('base', 'task'):
        ok, reason = arm_pose.allowed(command, HOME)
        assert not ok and 'SR-6' in reason


def test_unknown_command_refused():
    """Anything else is refused."""
    assert not arm_pose.allowed('joints', TRANSPORT)[0]


def test_command_line():
    """The script entry returns 0 when allowed, 1 with a printed reason when refused."""
    assert arm_pose.main(['allowed', 'arm', *map(str, TRANSPORT)]) == 0
    assert arm_pose.main(['allowed', 'arm', *map(str, PARK_TECH)]) == 1
    assert arm_pose.main(['classify', *map(str, PARK_MIRROR)]) == 0
