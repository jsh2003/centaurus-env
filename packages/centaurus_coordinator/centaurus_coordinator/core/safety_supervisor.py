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
Safety supervisor: decide STOP and the SR-6 interlock from the robots' status (SD5.5).

Owner role: coordinator / sequencer (Hof); rules reviewed by safety (Rico).
Requirements: SR-4 (after a stop nothing moves until reset), SR-5 (connection loss or software
failure -> stop, no new arm moves), SR-6 (base drives only with the arm in transport posture).

What it does:
    Pure decisions on a snapshot of the latest ArmStatus / BaseStatus and their AGE (receive time).
    A status older than status_timeout_s counts as connection lost. The operator heartbeat (from
    the operator laptop, ADR-008) older than operator_heartbeat_timeout_s counts as a lost
    operator link: with every node on the Ridgeback PC it is the only input that notices it. The
    task runner calls evaluate() every tick; stop = True -> Event.SAFETY_STOP (only meaningful in
    moving states).

Called by: centaurus_coordinator.core.task_runner.
Calls: centaurus_coordinator.core.state_machine (State), centaurus_coordinator.core.result.

Units: seconds.

Deliberately NOT done here: no velocity limits (enforced in base_interface / arm_interface), no
    publishing, no hardware e-stop (the Ridgeback's own stop chain stays primary).
"""

from dataclasses import dataclass

from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.state_machine import MOVING_STATES, State


@dataclass(frozen=True)
class SafetyInputs:
    """
    Snapshot of the robot status as seen by the coordinator.

    Attributes
    ----------
    arm_in_transport
        Latest ArmStatus.in_transport_posture.
    arm_status_age_s
        Time since the latest ArmStatus arrived [s]; inf if never.
    base_status_age_s
        Time since the latest BaseStatus arrived [s]; inf if never.
    base_estop
        Latest BaseStatus.estop.
    base_watchdog_tripped
        Latest BaseStatus.watchdog_tripped.
    operator_heartbeat_age_s
        Time since the latest operator heartbeat arrived [s]; inf if never (ADR-008). No default:
        every caller must say how old it is, so the check can never be skipped silently.

    """

    arm_in_transport: bool
    arm_status_age_s: float
    base_status_age_s: float
    base_estop: bool
    base_watchdog_tripped: bool
    operator_heartbeat_age_s: float


@dataclass(frozen=True)
class SafetyDecision:
    """
    Result of one evaluation.

    Attributes
    ----------
    stop
        True -> both robots must stop now (Event.SAFETY_STOP).
    reason
        Human-readable reason, e.g. 'base status lost for 1.2 s (SR-5)'.

    """

    stop: bool
    reason: str = ''


class SafetySupervisor:
    """Stateless safety rules with a configurable status timeout."""

    def __init__(self, status_timeout_s: float = 1.0,
                 operator_heartbeat_timeout_s: float = 0.5) -> None:
        """
        Create the supervisor.

        Parameters
        ----------
        status_timeout_s
            Status age [s] above which the link counts as lost
            (task.status_timeout_s, proposal 1.0 s).
        operator_heartbeat_timeout_s
            Operator heartbeat age [s] above which the operator link counts as lost
            (task.operator_heartbeat_timeout_s, proposal 0.5 s, ADR-008).

        """
        self.status_timeout_s = status_timeout_s
        self.operator_heartbeat_timeout_s = operator_heartbeat_timeout_s

    def evaluate(self, state: State, inputs: SafetyInputs) -> SafetyDecision:
        """
        Decide whether the robots must stop in the current state.

        Parameters
        ----------
        state
            Current coordinator state.
        inputs
            Latest status snapshot.

        Returns
        -------
            SafetyDecision(stop=True, reason) in a moving state if: e-stop active, base watchdog
            tripped, arm or base status older than status_timeout_s (SR-5), or the arm left the
            transport posture during BASE_MOVE (SR-6). Outside moving states stop is False (nothing
            moves; acceptance of new tasks is handled by may_accept_task).

        """
        if state not in MOVING_STATES:
            return SafetyDecision(False)
        problems = self._link_problems(inputs)
        if state is State.BASE_MOVE and not inputs.arm_in_transport:
            problems.append('arm left the transport posture while the base drives (SR-6)')
        if problems:
            return SafetyDecision(True, problems[0])
        return SafetyDecision(False)

    def may_start_base_move(self, inputs: SafetyInputs) -> Result:
        """
        Return Ok() if the base may start driving, else Refused (SR-6 interlock).

        Parameters
        ----------
        inputs
            Latest status snapshot.

        Returns
        -------
            Refused('arm not in transport posture (SR-6)') or a stale-status reason, else Ok().

        """
        problems = []
        if not inputs.arm_in_transport:
            problems.append('arm not in transport posture (SR-6)')
        problems += self._link_problems(inputs)
        return Refused('; '.join(problems)) if problems else Ok()

    def may_accept_task(self, reset_required: bool, inputs: SafetyInputs) -> Result:
        """
        Return Ok() if a new ExecuteTask goal may be accepted (SR-4, SR-5).

        Parameters
        ----------
        reset_required
            TaskStateMachine.reset_required.
        inputs
            Latest status snapshot.

        Returns
        -------
            Refused('manual reset required after STOP (SR-4)'), Refused on stale status or
            e-stop, else Ok().

        """
        problems = []
        if reset_required:
            problems.append('manual reset required after STOP (SR-4)')
        problems += self._link_problems(inputs)
        return Refused('; '.join(problems)) if problems else Ok()

    def _link_problems(self, inputs: SafetyInputs) -> list[str]:
        """
        List e-stop, watchdog and stale-status problems, most severe first.

        A status counts as fresh only if its age is <= status_timeout_s; NaN or inf is stale.

        Parameters
        ----------
        inputs
            Latest status snapshot.

        Returns
        -------
        list[str]
            Reasons with numbers and requirement IDs; empty if everything is fine.

        """
        problems = []
        if inputs.base_estop:
            problems.append('base e-stop active (SR-5)')
        if inputs.base_watchdog_tripped:
            problems.append('base watchdog tripped (SR-5)')
        age = inputs.operator_heartbeat_age_s
        if not age <= self.operator_heartbeat_timeout_s:  # NaN and inf count as lost
            problems.append(f'operator heartbeat lost for {age:.1f} s '
                            f'(timeout {self.operator_heartbeat_timeout_s:.1f} s, SR-5)')
        for name, age in (('base', inputs.base_status_age_s), ('arm', inputs.arm_status_age_s)):
            if not age <= self.status_timeout_s:  # written so that NaN counts as stale
                problems.append(f'{name} status lost for {age:.1f} s '
                                f'(timeout {self.status_timeout_s:.1f} s, SR-5)')
        return problems
