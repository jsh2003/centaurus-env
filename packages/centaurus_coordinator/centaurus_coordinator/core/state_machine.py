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
Task state machine of the coordinator (SD5.5, FR-7, FR-8, SR-4).

Owner role: coordinator / sequencer (Hof). States and names agreed at the Intermediate Review
(slide 25, CLAUDE.md §5):

    IDLE -> VALIDATE -> ARM_TRANSPORT -> BASE_MOVE -> ARM_REACH -> DONE -> IDLE

    Base-only task (ADR-015, 2 Dec): BASE_MOVE -> DONE on BASE_ONLY_SUCCEEDED; ARM_REACH is
    skipped and the arm stays in the transport posture. Same FAILED / STOP rules.

    FAILED target out of reach, base too slow / time limit, arm cannot reach from where the base
            stopped. The robot already stands still -> back to IDLE BY ITSELF (ACKNOWLEDGED, sent
            by the task runner right after the result), no retry.
    STOP    operator cancel, safety limit exceeded, connection lost — ONLY from the three moving
            states. Both robots stop within 1 s, pending goals are discarded, a MANUAL RESET is
            required (SR-4): only RESET leaves STOP, and no task is accepted before it.

TRANSITIONS (below) is the complete, agreed table and therefore written out;
TaskStateMachine.handle is the stub that applies it. Any (state, event) pair not in the table is
REFUSED with a reason and the state stays unchanged.

Called by: centaurus_coordinator.core.task_runner, task_server_node (status).
Calls: nothing.

Deliberately NOT done here: no robot calls, no timing (task_runner), no ROS.

Units and frames: none (no physical quantities in this file).
"""

from dataclasses import dataclass
from enum import Enum


class State(Enum):
    """Coordinator states (names published in TaskStatus.state)."""

    IDLE = 'IDLE'
    VALIDATE = 'VALIDATE'
    ARM_TRANSPORT = 'ARM_TRANSPORT'
    BASE_MOVE = 'BASE_MOVE'
    ARM_REACH = 'ARM_REACH'
    DONE = 'DONE'
    FAILED = 'FAILED'
    STOP = 'STOP'


class Event(Enum):
    """Inputs of the state machine."""

    TASK_ACCEPTED = 'TASK_ACCEPTED'          # ExecuteTask goal accepted
    VALIDATION_PASSED = 'VALIDATION_PASSED'  # target reachable, base goal computed
    VALIDATION_FAILED = 'VALIDATION_FAILED'  # target refused with a reason (FR-3)
    STEP_SUCCEEDED = 'STEP_SUCCEEDED'        # current arm/base step confirmed complete
    STEP_FAILED = 'STEP_FAILED'              # step failed or timed out (robot stopped)
    CANCEL = 'CANCEL'                        # operator cancel (FR-8)
    SAFETY_STOP = 'SAFETY_STOP'              # limit exceeded, e-stop, connection lost (SR-5)
    BASE_ONLY_SUCCEEDED = 'BASE_ONLY_SUCCEEDED'  # base arrived in a base-only task (ADR-015)
    ACKNOWLEDGED = 'ACKNOWLEDGED'            # result sent; DONE / FAILED return to IDLE
    RESET = 'RESET'                          # operator reset service (SR-4)


MOVING_STATES = frozenset({State.ARM_TRANSPORT, State.BASE_MOVE, State.ARM_REACH})

TRANSITIONS: dict[tuple[State, Event], State] = {
    (State.IDLE, Event.TASK_ACCEPTED): State.VALIDATE,
    (State.VALIDATE, Event.VALIDATION_PASSED): State.ARM_TRANSPORT,
    (State.VALIDATE, Event.VALIDATION_FAILED): State.FAILED,
    (State.VALIDATE, Event.CANCEL): State.FAILED,            # nothing moved yet: no STOP needed
    (State.ARM_TRANSPORT, Event.STEP_SUCCEEDED): State.BASE_MOVE,
    (State.BASE_MOVE, Event.STEP_SUCCEEDED): State.ARM_REACH,
    (State.ARM_REACH, Event.STEP_SUCCEEDED): State.DONE,
    (State.BASE_MOVE, Event.BASE_ONLY_SUCCEEDED): State.DONE,  # base-only task (ADR-015)
    (State.ARM_TRANSPORT, Event.STEP_FAILED): State.FAILED,
    (State.BASE_MOVE, Event.STEP_FAILED): State.FAILED,
    (State.ARM_REACH, Event.STEP_FAILED): State.FAILED,
    (State.ARM_TRANSPORT, Event.CANCEL): State.STOP,
    (State.BASE_MOVE, Event.CANCEL): State.STOP,
    (State.ARM_REACH, Event.CANCEL): State.STOP,
    (State.ARM_TRANSPORT, Event.SAFETY_STOP): State.STOP,
    (State.BASE_MOVE, Event.SAFETY_STOP): State.STOP,
    (State.ARM_REACH, Event.SAFETY_STOP): State.STOP,
    (State.DONE, Event.ACKNOWLEDGED): State.IDLE,
    (State.FAILED, Event.ACKNOWLEDGED): State.IDLE,
    (State.STOP, Event.RESET): State.IDLE,
}


@dataclass(frozen=True)
class Transition:
    """
    Outcome of handling one event.

    Attributes
    ----------
    previous
        State before the event.
    event
        The event.
    new
        State after the event (== previous if refused).
    accepted
        False if (previous, event) is not in TRANSITIONS.
    reason
        Reason text for refusals or the reason passed with the event.

    """

    previous: State
    event: Event
    new: State
    accepted: bool
    reason: str = ''


class TaskStateMachine:
    """Apply TRANSITIONS and keep the SR-4 reset_required flag."""

    def __init__(self) -> None:
        """Start in IDLE without a pending reset."""
        self.state = State.IDLE
        self.reset_required = False

    @property
    def is_moving(self) -> bool:
        """
        Return True in ARM_TRANSPORT, BASE_MOVE and ARM_REACH.

        Returns
        -------
        bool
            True in ARM_TRANSPORT, BASE_MOVE and ARM_REACH.

        """
        return self.state in MOVING_STATES

    def handle(self, event: Event, reason: str = '') -> Transition:
        """
        Apply one event.

        Parameters
        ----------
        event
            The event to apply.
        reason
            Why it happened (stored in the Transition, published in TaskStatus.message).

        Returns
        -------
            Transition with accepted = False and an explanatory reason if the pair is not in
            TRANSITIONS (e.g. "TASK_ACCEPTED refused in STOP: manual reset required (SR-4)").

        """
        previous = self.state
        new = TRANSITIONS.get((previous, event))
        if new is None:
            refusal = f'{event.value} refused in {previous.value}'
            if previous is State.STOP:
                refusal += ': manual reset required (SR-4)'
            return Transition(previous, event, previous, accepted=False, reason=refusal)
        if new is State.STOP:
            self.reset_required = True
        elif previous is State.STOP:  # only RESET leaves STOP (TRANSITIONS)
            self.reset_required = False
        self.state = new
        return Transition(previous, event, new, accepted=True, reason=reason)
