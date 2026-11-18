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
Arm interlock of the base: drive only with a fresh ArmStatus in transport posture (SR-6, SR-5).

Owner role: base motion layer (Lartey); behaviour reviewed by safety (Rico).

What it does:
    base_interface may move the platform only while the arm is in its transport posture (SR-6).
    check_arm_interlock() decides that from the latest ArmStatus and its receive time:
      - no ArmStatus yet                         -> refused (fail-safe)
      - ArmStatus older than base.arm_status_timeout_s -> refused (arm link lost, SR-5)
      - in_transport_posture false               -> refused (SR-6)
    The same check runs when a MoveBase goal arrives (refuse) and in every control cycle while
    driving (stop and abort in the same cycle).
    The age limit is shorter than task.status_timeout_s on purpose (ADR-008): arm_interface goes
    silent when its joint states are older than arm.joint_state_timeout_s (Kinova link lost), and
    the base must stand within 1 s: joint-state timeout + this limit + one control period < 1 s.
    task_server then sees the silent ArmStatus as a lost arm link and goes to STOP (manual reset).

Called by: base_interface_node (_execute_move_base, _control_step).
Calls: centaurus_base.core.result.

Units: seconds on the monotonic clock of the node host (receive time, not header stamps). A gap
    exactly equal to the limit is still fresh, longer is stale (same rule as core.watchdog).

Deliberately NOT done here: no latch (the stop is final for the goal; task_server's STOP and the
    reset service handle the restart, SR-4), no publishing, no check of the arm joints themselves.
"""

from dataclasses import dataclass
import math

from centaurus_base.core.result import Ok, Refused, Result


@dataclass(frozen=True)
class ArmStatusSample:
    """
    The part of the latest ArmStatus the interlock needs.

    Attributes
    ----------
    in_transport_posture
        ArmStatus.in_transport_posture.
    received_s
        Monotonic receive time [s] in base_interface.

    """

    in_transport_posture: bool
    received_s: float


def check_arm_interlock(sample: ArmStatusSample | None, now_s: float,
                        max_age_s: float) -> Result:
    """
    Return Ok if the base may move, else Refused with the reason.

    Parameters
    ----------
    sample
        Latest ArmStatus sample; None if none has arrived yet.
    now_s
        Current monotonic time [s].
    max_age_s
        base.arm_status_timeout_s [s], > 0.

    Returns
    -------
        Ok() or Refused(reason), e.g. 'ArmStatus stale: 0.62 s > 0.50 s (arm link lost, SR-5)'.

    Raises
    ------
    ValueError
        If max_age_s is not a positive finite number.

    """
    if not (math.isfinite(max_age_s) and max_age_s > 0.0):
        raise ValueError(f'base.arm_status_timeout_s must be > 0, got {max_age_s}')
    if sample is None:
        return Refused('no ArmStatus received yet: arm transport posture unknown (SR-6)')
    age_s = now_s - sample.received_s
    if not age_s <= max_age_s:  # written so that NaN counts as stale
        return Refused(f'ArmStatus stale: {age_s:.2f} s > {max_age_s:.2f} s '
                       '(arm link lost, SR-5)')
    if not sample.in_transport_posture:
        return Refused('arm not in transport posture (SR-6)')
    return Ok()
