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
Shared result types Ok / Refused for every decision that may be refused with a reason (SD5.2).

Owner role: arm motion layer (Lartey). Requirement link: SR-3 and FR-3 demand that requests above a
limit or unreachable targets are REFUSED WITH A REASON, never silently clipped. Every check in
centaurus_arm.core returns Ok(value) or Refused(reason) instead of raising or returning bare
booleans.

Called by: centaurus_arm.core.named_poses, limits, ik_backend; arm_interface_node.
Calls: nothing.

This is the only implemented module in centaurus_arm.core: it is a data type, not logic.

Deliberately NOT done here: no logging, no ROS message conversion (the node maps Refused.reason to
the 'reason' field of MoveArm / ComputeArmGoal).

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
        Payload, e.g. a tuple of 7 joint angles [rad].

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
        'duration 5.0 s < minimum 8.0 s (SR-3)'.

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
