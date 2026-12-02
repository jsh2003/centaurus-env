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
L1 TDD tests for centaurus_coordinator.core.state_machine (SD5.5, FR-7, FR-8, SR-4).

TDD: written before the implementation (red); the xfail markers were removed once
TaskStateMachine was implemented (green, 17 Nov 2026).

Called by: pytest (colcon test). Calls: centaurus_coordinator.core.state_machine.
Units and frames: none (discrete states and events).
Deliberately NOT done here: no ROS (L1).

Owner role: coordinator / sequencer (Hof) (module under test), reviewed by verification (Rico).
"""

from centaurus_coordinator.core.state_machine import Event, State, TaskStateMachine
import pytest

HAPPY_PATH = [Event.TASK_ACCEPTED, Event.VALIDATION_PASSED, Event.STEP_SUCCEEDED,
              Event.STEP_SUCCEEDED, Event.STEP_SUCCEEDED]


def drive(machine, events):
    """Apply events in order and return the list of states after each one."""
    return [machine.handle(event).new for event in events]


def test_happy_path_runs_steps_in_order():
    """Visit VALIDATE, ARM_TRANSPORT, BASE_MOVE, ARM_REACH, DONE, then IDLE (FR-7)."""
    machine = TaskStateMachine()
    assert drive(machine, HAPPY_PATH) == [State.VALIDATE, State.ARM_TRANSPORT, State.BASE_MOVE,
                                          State.ARM_REACH, State.DONE]
    assert machine.handle(Event.ACKNOWLEDGED).new is State.IDLE


def test_failed_returns_to_idle_without_retry():
    """
    Go FAILED -> IDLE by itself after a refused target; never re-enter a moving state.

    Requirement: FR-7.
    """
    machine = TaskStateMachine()
    states = drive(machine, [Event.TASK_ACCEPTED, Event.VALIDATION_FAILED, Event.ACKNOWLEDGED])
    assert states == [State.VALIDATE, State.FAILED, State.IDLE]
    assert not machine.reset_required
    retry = machine.handle(Event.VALIDATION_PASSED)
    assert not retry.accepted and machine.state is State.IDLE


@pytest.mark.parametrize('failing_step', [2, 3, 4])
def test_step_failure_goes_to_failed_from_every_moving_state(failing_step):
    """
    Enter FAILED (not STOP) when a step fails in ARM_TRANSPORT, BASE_MOVE or ARM_REACH.

    Requirement: FR-7, SR-4.
    """
    machine = TaskStateMachine()
    drive(machine, HAPPY_PATH[:failing_step])
    assert machine.is_moving
    assert machine.handle(Event.STEP_FAILED, 'time limit').new is State.FAILED
    assert machine.handle(Event.ACKNOWLEDGED).new is State.IDLE


def test_stop_requires_manual_reset():
    """Enter STOP on cancel in BASE_MOVE, refuse new tasks until RESET (SR-4)."""
    machine = TaskStateMachine()
    drive(machine, HAPPY_PATH[:3])
    assert machine.state is State.BASE_MOVE
    assert machine.handle(Event.CANCEL, 'operator cancel').new is State.STOP
    assert machine.reset_required
    refused = machine.handle(Event.TASK_ACCEPTED)
    assert not refused.accepted and 'reset' in refused.reason.lower()
    assert not machine.handle(Event.ACKNOWLEDGED).accepted
    assert machine.state is State.STOP
    assert machine.handle(Event.RESET).new is State.IDLE
    assert not machine.reset_required
    assert machine.handle(Event.TASK_ACCEPTED).new is State.VALIDATE


@pytest.mark.parametrize('event', [Event.CANCEL, Event.SAFETY_STOP])
@pytest.mark.parametrize('moving_prefix', [2, 3, 4])
def test_cancel_and_safety_stop_from_every_moving_state(event, moving_prefix):
    """
    Enter STOP from ARM_TRANSPORT, BASE_MOVE and ARM_REACH on cancel or safety stop.

    Requirement: FR-7, SR-4.
    """
    machine = TaskStateMachine()
    drive(machine, HAPPY_PATH[:moving_prefix])
    assert machine.handle(event).new is State.STOP


def test_stop_only_from_moving_states():
    """
    Refuse SAFETY_STOP in IDLE and DONE (nothing moves); cancel in VALIDATE gives FAILED.

    Requirement: FR-7, SR-4.
    """
    machine = TaskStateMachine()
    assert not machine.handle(Event.SAFETY_STOP).accepted and machine.state is State.IDLE
    machine.handle(Event.TASK_ACCEPTED)
    assert machine.handle(Event.CANCEL).new is State.FAILED
    assert not machine.reset_required


def test_reset_outside_stop_is_refused():
    """
    Refuse RESET in IDLE and keep the state.

    Requirement: FR-7, SR-4.
    """
    machine = TaskStateMachine()
    transition = machine.handle(Event.RESET)
    assert not transition.accepted and transition.reason
    assert machine.state is State.IDLE


def test_second_task_refused_while_busy():
    """
    Refuse TASK_ACCEPTED while a task is running.

    Requirement: FR-7, SR-4.
    """
    machine = TaskStateMachine()
    drive(machine, HAPPY_PATH[:2])
    assert not machine.handle(Event.TASK_ACCEPTED).accepted
    assert machine.state is State.ARM_TRANSPORT


def test_base_only_task_ends_after_base_move():
    """
    Go BASE_MOVE -> DONE on BASE_ONLY_SUCCEEDED, then IDLE; ARM_REACH is skipped.

    Requirement: FR-7 (each step only after the previous one), ADR-015 (base-only task).
    """
    machine = TaskStateMachine()
    states = drive(machine, [Event.TASK_ACCEPTED, Event.VALIDATION_PASSED, Event.STEP_SUCCEEDED,
                             Event.BASE_ONLY_SUCCEEDED, Event.ACKNOWLEDGED])
    assert states == [State.VALIDATE, State.ARM_TRANSPORT, State.BASE_MOVE, State.DONE,
                      State.IDLE]
    assert not machine.reset_required


@pytest.mark.parametrize('prefix', [[], [Event.TASK_ACCEPTED],
                                    [Event.TASK_ACCEPTED, Event.VALIDATION_PASSED],
                                    HAPPY_PATH[:4]])
def test_base_only_success_refused_outside_base_move(prefix):
    """
    Refuse BASE_ONLY_SUCCEEDED in IDLE, VALIDATE, ARM_TRANSPORT and ARM_REACH (state unchanged).

    The transport step can never be skipped by it (SR-6). Requirement: FR-7, ADR-015.
    """
    machine = TaskStateMachine()
    drive(machine, prefix)
    before = machine.state
    transition = machine.handle(Event.BASE_ONLY_SUCCEEDED)
    assert not transition.accepted and machine.state is before
