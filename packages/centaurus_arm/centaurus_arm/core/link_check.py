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
Kinova link check: is the last complete arm joint state fresh enough? (SD5.2, SR-5, ADR-008).

Owner role: arm motion layer (Lartey).

What it does:
    Specification V1.4 SR-5 includes a lost link between the onboard computer and the Kinova. The
    only sign of it in arm_interface is that complete arm joint states stop arriving (dead Kortex
    driver, cable, arm power). joint_state_problem() turns the age of the last complete joint state
    into a reason, or None while it is fresh. arm_interface then:
      - publishes NO ArmStatus while there is a reason, so task_server sees a lost arm link (STOP,
        manual reset, SR-4) and base_interface sees a stale ArmStatus and stops the base (SR-6
        interlock, centaurus_base.core.arm_interlock);
      - refuses new MoveArm goals and ComputeArmGoal requests with the reason.
    Stop chain of the base: arm.joint_state_timeout_s + base.arm_status_timeout_s + one base
    control period must stay below 1 s (checked by centaurus_coordinator config_schema).

Called by: arm_interface_node (_publish_status, _execute_move_arm, _on_compute_arm_goal).
Calls: nothing (pure Python).

Units: seconds on the monotonic clock of the node host (receive time, not header stamps, so the
    check does not depend on synchronised clocks). A gap exactly equal to the timeout is still
    fresh, longer is stale (same rule as centaurus_base.core.watchdog).

Deliberately NOT done here: no publishing, no cancel of a running trajectory (over a dead link the
    Kortex controller holds its last command), no detection of arm power loss as such.
"""

import math


def joint_state_problem(last_complete_rx_s: float | None, now_s: float,
                        timeout_s: float) -> str | None:
    """
    Return why the arm joint state is not usable, or None while it is fresh.

    Parameters
    ----------
    last_complete_rx_s
        Monotonic receive time [s] of the last joint state that contained all 7 arm joints;
        None if none has arrived yet.
    now_s
        Current monotonic time [s].
    timeout_s
        arm.joint_state_timeout_s [s], > 0.

    Returns
    -------
    str | None
        None if fresh; otherwise a reason naming the measured gap, e.g.
        'arm joint state stale: 0.42 s > 0.30 s (Kinova link lost?, SR-5)'.

    Raises
    ------
    ValueError
        If timeout_s is not a positive finite number.

    """
    if not (math.isfinite(timeout_s) and timeout_s > 0.0):
        raise ValueError(f'arm.joint_state_timeout_s must be > 0, got {timeout_s}')
    if last_complete_rx_s is None:
        return 'no complete arm joint state yet (SR-5)'
    gap_s = now_s - last_complete_rx_s
    if not gap_s <= timeout_s:  # written so that NaN counts as stale
        return (f'arm joint state stale: {gap_s:.2f} s > {timeout_s:.2f} s '
                '(Kinova link lost?, SR-5)')
    return None
