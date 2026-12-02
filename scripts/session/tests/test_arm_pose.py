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
"""Tests of the arm-pose guard of the session script (runbook 5.4, SR-6, FR-6)."""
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
INTERRUPTED = (0.0, 6.6, -180.0, -133.4, 0.0, 17.2, 90.0)      # robot 1 Dec, home -> transport cut
TASK_GOAL = (0.2, 33.8, 180.0, -88.4, 0.0, -57.9, 0.2)         # IK of task 0.865 / 0 / 0.619
LOW_REACH = (0.0, 100.0, 0.0, 100.0, 0.0, 60.0, 90.0)          # wrist folded down below the plate
HIGH_SWING = (0.0, 60.0, 180.0, 110.0, 0.0, 60.0, 90.0)        # path to transport passes 1.0 m

try:
    import centaurus_arm.core.kinematics  # noqa: F401
    HAVE_MODEL = True
except ImportError:
    HAVE_MODEL = False
needs_model = pytest.mark.skipif(not HAVE_MODEL, reason='source the workspace (centaurus_arm)')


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


def test_named_pose_from_transport_or_home_without_model():
    """From transport or home a named pose needs no path check (validated on the robot)."""
    for pose in (TRANSPORT, HOME):
        for name in ('transport', 'home'):
            assert arm_pose.allowed('arm', pose, name)[0]
    ok, reason = arm_pose.allowed('arm', TRANSPORT, 'zero')
    assert not ok and 'unknown named pose' in reason


@needs_model
@pytest.mark.parametrize('pose', [INTERRUPTED, TASK_GOAL, AFTER_TASK])
def test_other_pose_allowed_when_the_direct_path_is_safe(pose):
    """An interrupted move or a reached task goal may go back to transport or home."""
    assert arm_pose.classify(pose) == 'other'
    for name in ('transport', 'home'):
        assert arm_pose.allowed('arm', pose, name) == (True, '')
    assert arm_pose.allowed('task', pose) == (True, '')


@needs_model
def test_other_pose_refused_when_the_direct_path_is_unsafe():
    """A pose with the flange near the plate is refused with the place on the path."""
    assert arm_pose.classify(LOW_REACH) == 'other'
    assert arm_pose.path_problem(LOW_REACH, arm_pose.POSES['transport'])
    ok, reason = arm_pose.allowed('arm', LOW_REACH, 'transport')
    assert not ok and 'not safe' in reason
    ok, reason = arm_pose.allowed('task', LOW_REACH)
    assert not ok and 'transport' in reason
    ok, reason = arm_pose.allowed('task', HIGH_SWING)
    assert not ok and 'overhead' in reason and '% ' in reason


@needs_model
def test_park_path_fails_the_envelope():
    """The model agrees with the park rule: park -> transport dips into the plate."""
    assert 'above the plate' in arm_pose.path_problem(PARK_TECH, arm_pose.POSES['transport'])


def test_out_of_limits_blocks_everything_but_the_park_steps():
    """J4 beyond 145 deg (25 Nov) is a STOP for every arm or base command (runbook 5.4)."""
    assert arm_pose.classify(OUT_OF_LIMIT) == 'out_of_limits'
    for command in ('arm', 'base', 'task'):
        ok, reason = arm_pose.allowed(command, OUT_OF_LIMIT)
        assert not ok and 'limit' in reason


def test_base_only_from_transport():
    """The base needs the transport posture (SR-6); a task from transport needs no path check."""
    assert arm_pose.allowed('base', TRANSPORT)[0] and arm_pose.allowed('task', TRANSPORT)[0]
    for pose in (HOME, INTERRUPTED, TASK_GOAL):
        ok, reason = arm_pose.allowed('base', pose)
        assert not ok and 'SR-6' in reason


@needs_model
def test_task_from_home_goes_to_transport_first():
    """task_server moves the arm to transport first, so a task from home is allowed."""
    assert arm_pose.allowed('task', HOME) == (True, '')


def test_unknown_command_refused():
    """Anything else is refused."""
    assert not arm_pose.allowed('joints', TRANSPORT)[0]


def test_command_line():
    """The script entry returns 0 when allowed, 1 with a printed reason when refused."""
    assert arm_pose.main(['allowed', 'arm', 'home', *map(str, TRANSPORT)]) == 0
    assert arm_pose.main(['allowed', 'arm', 'transport', *map(str, PARK_TECH)]) == 1
    assert arm_pose.main(['allowed', 'base', *map(str, HOME)]) == 1
    assert arm_pose.main(['allowed', 'arm', *map(str, TRANSPORT)]) == 2  # name missing
    assert arm_pose.main(['classify', *map(str, PARK_MIRROR)]) == 0


PRE_PARK = (179.0, 77.8, 180.0, -95.9, 0.0, -90.3, 90.0)       # robot 1 Dec, park_steps prepark
STUCK_HALFWAY = (0.0, -1.7, 180.0, -121.9, 0.0, -55.5, 80.9)   # robot 1 Dec 16:57, SUCCEEDED, no motion


@pytest.mark.parametrize('joints, name, expected', [
    (TRANSPORT, 'transport', True),
    ((0.0, -19.99, -180.0, -144.0, 0.0, -50.0, 90.0), 'transport', True),  # 1 Dec, J3 at -180
    ((359.5, -20.5, 181.5, -142.5, 0.3, -48.6, 451.0), 'transport', True),  # within 2 deg, wrapped
    (HOME, 'home', True),
    (INTERRUPTED, 'home', False),          # 1 Dec 16:07: Kinova fault halfway, SUCCEEDED reported
    (INTERRUPTED, 'transport', False),
    (STUCK_HALFWAY, 'transport', False),   # 1 Dec 16:57: the arm ignored the goal
    ((0.0, -20.0, 180.0, -141.5, 0.0, -50.0, 90.0), 'transport', False),  # 2.5 deg off
])
def test_arrived(joints, name, expected):
    """After a MoveArm the joints must be within 2 deg of the named pose (F1)."""
    assert arm_pose.arrived(joints, name) is expected


def test_arrival_errors_wrap_continuous_joints():
    """Continuous joints are compared modulo 360, J2 / J4 / J6 are not."""
    errors = arm_pose.arrival_errors((359.0, -20.0, -179.0, -144.0, 0.0, -50.0, 90.0), 'transport')
    assert errors == pytest.approx([-1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0])


def test_pre_park_counts_as_park():
    """Pre-park (rest pose of option A, 1 Dec) is a park pose: only the park steps may run."""
    assert arm_pose.classify(PRE_PARK) == 'park'
    for command in ('arm', 'base', 'task'):
        assert not arm_pose.allowed(command, PRE_PARK, 'transport')[0]


def test_command_line_arrived():
    """'arrived' returns 0 at the pose, 1 away from it, 2 for an unknown name."""
    assert arm_pose.main(['arrived', 'transport', *map(str, TRANSPORT)]) == 0
    assert arm_pose.main(['arrived', 'home', *map(str, INTERRUPTED)]) == 1
    assert arm_pose.main(['arrived', 'park', *map(str, TRANSPORT)]) == 2
