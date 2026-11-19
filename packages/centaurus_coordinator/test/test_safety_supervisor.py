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
L1 TDD tests for centaurus_coordinator.core.safety_supervisor (SD5.5, SR-4, SR-5, SR-6).

TDD: written before the implementation (red); the xfail markers were removed once
SafetySupervisor was implemented (green, 18 Nov 2026).

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.safety_supervisor.
Units and frames: status ages [s].
Deliberately NOT done here: no ROS (L1).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

from centaurus_coordinator.core.result import Ok, Refused
from centaurus_coordinator.core.safety_supervisor import SafetyInputs, SafetySupervisor
from centaurus_coordinator.core.state_machine import State
import pytest

SAFE = SafetyInputs(arm_in_transport=True, arm_status_age_s=0.1, base_status_age_s=0.1,
                    base_estop=False, base_watchdog_tripped=False,
                    operator_heartbeat_age_s=0.1)


def with_(**changes):
    """Return SAFE with some fields changed."""
    return SafetyInputs(**{**SAFE.__dict__, **changes})


def test_safe_inputs_do_not_stop():
    """
    Keep moving with fresh, safe inputs.

    Requirement: SR-5.
    """
    assert not SafetySupervisor().evaluate(State.BASE_MOVE, SAFE).stop


@pytest.mark.parametrize('changes, word', [
    ({'base_estop': True}, 'e-stop'),
    ({'base_watchdog_tripped': True}, 'watchdog'),
    ({'base_status_age_s': 1.2}, 'base status'),
    ({'arm_status_age_s': float('inf')}, 'arm status'),
])
def test_unsafe_inputs_stop_with_reason(changes, word):
    """Stop in a moving state on e-stop, watchdog, or lost status (connection loss, SR-5)."""
    decision = SafetySupervisor(status_timeout_s=1.0).evaluate(State.ARM_REACH, with_(**changes))
    assert decision.stop and word in decision.reason


def test_status_age_boundary_is_fresh():
    """
    Treat a status exactly status_timeout_s old as fresh.

    Requirement: SR-5.
    """
    supervisor = SafetySupervisor(status_timeout_s=1.0)
    assert not supervisor.evaluate(State.BASE_MOVE, with_(base_status_age_s=1.0)).stop


def test_arm_leaving_transport_during_base_move_stops():
    """Stop if the arm leaves the transport posture while the base drives (SR-6)."""
    decision = SafetySupervisor().evaluate(State.BASE_MOVE, with_(arm_in_transport=False))
    assert decision.stop and 'SR-6' in decision.reason
    assert not SafetySupervisor().evaluate(State.ARM_REACH, with_(arm_in_transport=False)).stop


def test_no_stop_outside_moving_states():
    """
    Do not request STOP in IDLE even with an active e-stop (nothing moves).

    Requirement: SR-4.
    """
    assert not SafetySupervisor().evaluate(State.IDLE, with_(base_estop=True)).stop


def test_base_move_interlock():
    """Refuse to start the base unless the arm is in the transport posture (SR-6)."""
    supervisor = SafetySupervisor()
    assert supervisor.may_start_base_move(SAFE) == Ok()
    refused = supervisor.may_start_base_move(with_(arm_in_transport=False))
    assert isinstance(refused, Refused) and 'transport' in refused.reason


def test_new_task_refused_until_reset():
    """Refuse a new task while reset is required (SR-4) or the link is lost (SR-5)."""
    supervisor = SafetySupervisor()
    assert isinstance(supervisor.may_accept_task(True, SAFE), Refused)
    assert isinstance(supervisor.may_accept_task(False, with_(base_status_age_s=5.0)), Refused)
    assert supervisor.may_accept_task(False, SAFE).ok


def test_nan_status_age_counts_as_lost():
    """
    Treat a NaN status age as lost (never as fresh), in evaluate and in both checks.

    Requirement: SR-5.
    """
    supervisor = SafetySupervisor(status_timeout_s=1.0)
    nan = with_(base_status_age_s=float('nan'))
    assert supervisor.evaluate(State.BASE_MOVE, nan).stop
    assert isinstance(supervisor.may_start_base_move(nan), Refused)
    assert isinstance(supervisor.may_accept_task(False, nan), Refused)


def test_lost_operator_heartbeat_stops_and_blocks_new_tasks():
    """
    Stop a moving task and refuse new ones while the operator heartbeat is lost (ADR-008).

    The heartbeat from the operator laptop is the only input that notices a lost operator link
    when every node runs on the Ridgeback PC. Exactly the timeout is still fresh; NaN is lost.

    Requirement: SR-5, SR-4.
    """
    supervisor = SafetySupervisor(status_timeout_s=1.0, operator_heartbeat_timeout_s=0.5)
    lost = with_(operator_heartbeat_age_s=0.6)
    decision = supervisor.evaluate(State.BASE_MOVE, lost)
    assert decision.stop and 'operator heartbeat' in decision.reason and 'SR-5' in decision.reason
    assert isinstance(supervisor.may_accept_task(False, lost), Refused)
    assert isinstance(supervisor.may_start_base_move(lost), Refused)
    assert not supervisor.evaluate(State.BASE_MOVE, with_(operator_heartbeat_age_s=0.5)).stop
    assert supervisor.evaluate(State.ARM_REACH,
                               with_(operator_heartbeat_age_s=float('nan'))).stop
    assert supervisor.evaluate(State.ARM_REACH,
                               with_(operator_heartbeat_age_s=float('inf'))).stop
