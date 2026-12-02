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
import threading

from centaurus_interfaces.msg import TaskStatus
from centaurus_tests.scenarios.client import ScenarioClient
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
    client.reset = lambda *a, **k: client.calls.append('reset') or True
    client.move_arm_two_steps = (
        lambda *a, **k: client.calls.append('arm') or (True, type('R', (), {'success': True,
                                                                            'reason': ''})()))
    client.drive_base = (
        lambda *a, **k: client.calls.append('base') or (True, type('R', (), {'success': True,
                                                                             'reason': ''})()))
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
    Reset automatically in the Digital Twin, then move arm and base back (trials continue).

    Requirement: VR-1 (unattended Digital Twin runs), SR-4 scope (robot only).
    """
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client('sim', reset_required=True)
    assert client.return_to(('odom', 0.0, 0.0, 0.0)) == ''
    assert client.calls == ['reset', 'arm', 'base']


@pytest.mark.parametrize('target', ['sim', 'real'])
def test_no_reset_when_none_is_required(monkeypatch, target):
    """Move back without any reset call when TaskStatus shows no pending reset (SR-4)."""
    monkeypatch.setattr('time.sleep', lambda _s: None)
    client = make_client(target, reset_required=False)
    assert client.return_to(('odom', 0.0, 0.0, 0.0)) == ''
    assert client.calls == ['arm', 'base']
