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
L1 tests of the SR-4 rule in ScenarioClient.return_to (SD5.6, SR-4, 2 Dec 2026).

On the robot a scenario script must never leave STOP by itself: it stops with a reason and the
operator decides. Only the Digital Twin resets automatically between trials.

Called by: pytest (colcon test). Calls: centaurus_tests.scenarios.client (no node is created:
    the client is built with __new__ and its ROS calls are replaced by recorders).
Units and frames: none checked here.
Deliberately NOT done here: no ROS graph (L1); the heartbeat flag of the YAML files is checked
    in centaurus_bringup/test/test_bringup_config.py.

Owner role: verification (Rico) (module under test), reviewed by verification (Rico).
"""

import logging
import math
import threading

from centaurus_interfaces.msg import TaskStatus
from centaurus_tests.scenarios.client import relative_pose, ScenarioClient
import pytest


def make_client(target: str, reset_required: bool) -> ScenarioClient:
    """Return a ScenarioClient without ROS whose latest TaskStatus is STOP (or IDLE)."""
    client = ScenarioClient.__new__(ScenarioClient)
    client.target = target
    client.lock = threading.Lock()
    status = TaskStatus()
    status.state = 'STOP' if reset_required else 'IDLE'
    status.reset_required = reset_required
    status.message = 'emergency stop pressed'
    client.task_status = [(0.0, status)]
    client.calls = []
    client.back_reasons = ['']
    client.reset = lambda *a, **k: client.calls.append('reset') or True
    client.move_arm_two_steps = (
        lambda *a, **k: client.calls.append('arm') or (True, type('R', (), {'success': True,
                                                                            'reason': ''})()))

    def drive_back(*_args, **_kwargs):
        """Record the call and return the next scripted reason ('' = success)."""
        client.calls.append('back')
        return client.back_reasons.pop(0) if client.back_reasons else ''
    client.drive_back = drive_back
    client.get_logger = lambda: logging.getLogger('test_scenario_client')
    return client


def test_robot_run_stops_after_a_stop_it_did_not_cause(monkeypatch):
    """
    Refuse to reset or move on the robot while a reset is required; name SR-4 and the stop.

    Requirement: SR-4 (nothing moves after a stop until an operator restarts).
    """
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client('real', reset_required=True)
    reason = client.return_to(('odom', 0.0, 0.0, 0.0))
    assert 'SR-4' in reason and 'emergency stop pressed' in reason
    assert client.calls == []


def test_sim_run_resets_and_continues(monkeypatch):
    """
    Reset automatically in the Digital Twin, then drive back through task_server.

    Requirement: VR-1 (unattended Digital Twin runs), SR-4 scope (robot only).
    """
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client('sim', reset_required=True)
    assert client.return_to(('odom', 0.0, 0.0, 0.0)) == ''
    assert client.calls == ['reset', 'back']


@pytest.mark.parametrize('target', ['sim', 'real'])
def test_no_reset_when_none_is_required(monkeypatch, target):
    """Drive back without any reset call when TaskStatus shows no pending reset (SR-4)."""
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client(target, reset_required=False)
    assert client.return_to(('odom', 0.0, 0.0, 0.0)) == ''
    assert client.calls == ['back']


@pytest.mark.parametrize('target, calls', [('sim', ['back', 'arm', 'back']),
                                           ('real', ['back'])])
def test_half_turn_split_only_in_the_sim(monkeypatch, target, calls):
    """
    Split the first transport move (ADR-011) by a direct MoveArm only in the Digital Twin.

    On the robot the refusal is returned: the operator folds the arm with the session script.
    Requirement: ADR-011, ADR-015 (no direct motion goals on the robot), VR-1.
    """
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client(target, reset_required=False)
    client.back_reasons = ['back to start: arm transport failed: half turn (ADR-011)', '']
    reason = client.return_to(('odom', 0.0, 0.0, 0.0))
    assert client.calls == calls
    assert (reason == '') == (target == 'sim')


def test_drive_back_sends_one_base_only_goal_in_the_current_task_frame():
    """
    Express the start pose in the task frame of now and send it as an ExecuteTask base_only goal.

    Now odom (1, 2, 90 deg); start odom (1, 1, 90 deg) lies 1 m behind: goal (-1, 0), heading 0.
    Requirement: ADR-015, ADR-013, ADR-007.
    """
    client = ScenarioClient.__new__(ScenarioClient)
    client.cfg = {'centaurus.task_frame_id': 'centaurus_task'}
    client.execute = 'execute-client'
    client.base_pose = lambda timeout_s=5.0: ('odom', 1.0, 2.0, math.pi / 2)
    sent = []
    client.send = lambda action, goal, *a, **k: sent.append((action, goal)) or type(
        'H', (), {'accepted': True})()
    client.result = lambda handle, timeout_s: type('R', (), {'success': True, 'reason': ''})()
    assert client.drive_back(('odom', 1.0, 1.0, math.pi / 2)) == ''
    action, goal = sent[0]
    assert action == 'execute-client' and goal.mode == 'base_only'
    assert goal.target.header.frame_id == 'centaurus_task'
    p, q = goal.target.pose.position, goal.target.pose.orientation
    assert (p.x, p.y, p.z) == pytest.approx((-1.0, 0.0, 0.0), abs=1e-9)
    assert (q.x, q.y, q.z, q.w) == pytest.approx((0.0, 0.0, 0.0, 1.0), abs=1e-9)


def test_drive_back_refused_when_the_odometry_frame_changed():
    """Send nothing when the start pose belongs to another odometry frame (ADR-007)."""
    client = ScenarioClient.__new__(ScenarioClient)
    client.base_pose = lambda timeout_s=5.0: ('odom_new', 0.0, 0.0, 0.0)
    client.send = lambda *a, **k: pytest.fail('no goal may be sent')
    assert 'frame' in client.drive_back(('odom', 0.0, 0.0, 0.0))


def test_relative_pose_matches_the_task_frame_convention():
    """Rotate and translate like task_frame.odom_to_task (ADR-013)."""
    assert relative_pose((1.0, 2.0, math.pi / 2), (1.0, 3.5, math.pi / 2)) == pytest.approx(
        (1.5, 0.0, 0.0), abs=1e-9)
