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
Arrival check of the base: within 10 cm AND 5 degrees (SD5.3, FR-4).

Owner role: base motion layer (SD5.3).

What it does:
    Computes the remaining position and heading error and decides arrival. FR-4: report arrival
    ONLY within 10 cm and 5 deg (base.position_tolerance_m, base.yaw_tolerance_deg). Both limits
    are inclusive with a numerical slack of 1e-9 so a pose exactly on the boundary counts as
    arrived.

Called by: motion_backend.CmdVelBackend, base_interface_node (result error fields).
Calls: centaurus_base.core.geometry.

Units: metres, degrees for the tolerance and the reported error (human readable), radians inside.

Deliberately NOT done here: no "settled for N cycles" logic (decide in the backend if the sysid
    shows overshoot), no external-measurement comparison (acceptance is measured externally).
"""

from dataclasses import dataclass

from centaurus_base.core.geometry import Pose2D

NUMERIC_SLACK = 1e-9  # inclusive boundary tolerance [m] / [deg]


@dataclass(frozen=True)
class GoalTolerance:
    """
    Arrival tolerance.

    Attributes
    ----------
    position_m
        Maximum distance of the base reference point to the goal [m] (0.10, FR-4).
    yaw_deg
        Maximum absolute heading error [deg] (5.0, FR-4).

    """

    position_m: float
    yaw_deg: float


def goal_error(pose: Pose2D, goal: Pose2D) -> tuple[float, float]:
    """
    Return (distance [m], absolute wrapped heading error [deg]) between pose and goal.

    Parameters
    ----------
    pose
        Measured base pose (world frame).
    goal
        Base goal in the same frame.

    Returns
    -------
    tuple[float, float]
        (distance [m], absolute wrapped heading error [deg]).

    """
    # TODO(SD5.3): 1. distance = hypot(goal.x - pose.x, goal.y - pose.y)
    # TODO(SD5.3): 2. heading = abs(degrees(geometry.wrap_angle(goal.yaw - pose.yaw)))
    raise NotImplementedError('SD5.3: goal_error')


def is_goal_reached(pose: Pose2D, goal: Pose2D, tolerance: GoalTolerance) -> bool:
    """
    Return True only if BOTH distance <= position_m and heading error <= yaw_deg (inclusive).

    Parameters
    ----------
    pose
        Measured base pose (from PoseSource, never from the commanded motion).
    goal
        Base goal in the same frame.
    tolerance
        Arrival tolerance.

    Returns
    -------
        True if arrived according to FR-4.

    """
    # TODO(SD5.3): 1. d, h = goal_error(pose, goal)
    # TODO(SD5.3): 2. return d <= position_m + NUMERIC_SLACK and h <= yaw_deg + NUMERIC_SLACK
    raise NotImplementedError('SD5.3: is_goal_reached')
