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
Shared result types Ok / Refused for decisions refused with a reason (SD5.4, SD5.5).

Owner role: coordinator (Hof). Requirement link: FR-3 and SR-3 demand that requests above a limit
are REFUSED WITH A REASON, never silently clipped. Every check in centaurus_coordinator.core
returns Ok(value) or Refused(reason) instead of raising or returning bare booleans.

Called by: centaurus_coordinator.core.*, task_server_node.
Calls: nothing.

Same types as centaurus_arm.core.result (copied so the packages stay independent). This is a
data type, not logic, and therefore implemented.

Deliberately NOT done here: no logging, no ROS message conversion (the node maps Refused.reason to
the 'reason' field of ExecuteTask).

Units and frames: none (no physical quantities in this file).
"""

from dataclasses import dataclass
from typing import Any, Union


@dataclass(frozen=True)
class Ok:
    """
    Successful result, optionally carrying a value.

    Attributes
    ----------
    value
        Payload, e.g. the base goal Pose2D.

    """

    value: Any = None

    @property
    def ok(self) -> bool:
        """
        Return True (lets callers write `if result.ok:` for both types).

        Returns
        -------
        bool
            The constant success flag of this result type.

        """
        return True


@dataclass(frozen=True)
class Refused:
    """
    Refusal with a human-readable reason.

    Attributes
    ----------
    reason
        Why the request was refused, including the limit, e.g.
        'target height 1.60 m above the reachable band 0.20 .. 1.20 m (FR-3)'.

    """

    reason: str

    @property
    def ok(self) -> bool:
        """
        Return False.

        Returns
        -------
        bool
            The constant success flag of this result type.

        """
        return False


Result = Union[Ok, Refused]
