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
Operator link check of the base: drive only while the operator laptop's heartbeat is fresh (SR-5).

Owner role: base motion layer (Lartey); SR-5 owner Hof (change of 2 Dec 2026).

What it does:
    check_operator_link() decides from the receive time of the latest operator heartbeat
    (/centaurus/operator_heartbeat, published by the operator_heartbeat node on the laptop)
    whether base_interface may keep driving:
      - no operator heartbeat yet                         -> refused (fail-safe)
      - older than task.operator_heartbeat_timeout_s      -> refused (operator link lost, SR-5)
    base_interface runs it when a MoveBase goal arrives and in every control cycle while a goal
    is active. task_server watches the same heartbeat and enters STOP; this check lets the base
    stop in the same cycle instead of waiting for task_server's cancel (lab 2 Dec, R7a: 0.91-1.07 s
    through task_server; R7c, where base_interface stopped by itself, 0.84-0.89 s).

Called by: base_interface_node (_refusal, _control_step).
Calls: centaurus_base.core.result.

Units: seconds on the monotonic clock of the node host (receive time, not header stamps). A gap
    exactly equal to the limit is still fresh, longer is stale (same rule as core.watchdog).

Deliberately NOT done here: no latch and no check while idle (an idle gap must not trip the base
    watchdog; task_server refuses new tasks without the heartbeat), no publishing.
"""

import math

from centaurus_base.core.result import Ok, Refused, Result


def check_operator_link(last_received_s: float | None, now_s: float, max_age_s: float) -> Result:
    """
    Check the operator heartbeat age for driving (SR-5).

    Parameters
    ----------
    last_received_s
        Monotonic receive time [s] of the latest operator heartbeat, None if none arrived.
    now_s
        Current monotonic time [s].
    max_age_s
        task.operator_heartbeat_timeout_s [s].

    Returns
    -------
    Result
        Ok() or Refused(reason), e.g. 'operator heartbeat lost: 0.52 s > 0.50 s (operator
        link lost, SR-5)'.

    """
    if last_received_s is None:
        return Refused('no operator heartbeat received (operator link lost, SR-5)')
    age_s = now_s - last_received_s
    if not age_s <= max_age_s or not math.isfinite(age_s):  # NaN counts as stale
        return Refused(f'operator heartbeat lost: {age_s:.2f} s > {max_age_s:.2f} s '
                       '(operator link lost, SR-5)')
    return Ok()
