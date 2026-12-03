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
Transport-posture check for the SR-6 interlock (SD5.2, SR-6).

Owner role: arm motion layer (Lartey).

What it does:
    Decides from the measured joint angles whether the arm is in the transport posture. The result
    is published as ArmStatus.in_transport_posture; base_interface and task_server only allow base
    motion while it is true (SR-6, defence in depth).

Called by: arm_interface_node on every joint state.
Calls: nothing (pure math).

Units: radians. Angle differences are wrapped to (-pi, pi], so -pi + 0.01 and pi - 0.01 are 0.02
rad apart (continuous joints of the Gen3). The wrap is essential: the sim reports continuous joints
as accumulated angles (J3 = +6.28 for a physical 0, 18 Nov), the Kortex driver wraps to [-pi, pi]
(ADR-011).

Deliberately NOT done here: no forward kinematics, no clearance computation to the plate (the
    transport pose itself is chosen so that it is clear; FR-6 handles arbitrary poses).
"""

from collections.abc import Sequence
import math


def joint_deviation(current: Sequence[float], reference: Sequence[float]) -> list[float]:
    """
    Return the absolute wrapped difference per joint [rad].

    Parameters
    ----------
    current
        Measured joint angles [rad].
    reference
        Reference joint angles [rad], same order.

    Returns
    -------
        List of |wrap(current_i - reference_i)| in [0, pi].

    Raises
    ------
    ValueError
        If the lengths differ.

    """
    if len(current) != len(reference):
        raise ValueError(f'{len(current)} measured but {len(reference)} reference joints')
    return [abs(math.atan2(math.sin(c - r), math.cos(c - r))) for c, r in zip(current, reference)]


def is_in_transport_posture(current: Sequence[float], transport: Sequence[float],
                            tolerance_rad: float) -> bool:
    """
    Return True if every joint is within tolerance_rad of the transport pose (inclusive).

    Parameters
    ----------
    current
        Measured joint angles [rad] from the joint states.
    transport
        Joint angles [rad] of the 'transport' named pose.
    tolerance_rad
        Allowed deviation per joint [rad] (arm.transport_tolerance_rad).

    Returns
    -------
        True if max(joint_deviation(current, transport)) <= tolerance_rad.

    Raises
    ------
    ValueError
        If the lengths differ or tolerance_rad < 0.

    """
    if not tolerance_rad >= 0.0:
        raise ValueError(f'tolerance must be >= 0, got {tolerance_rad}')
    return max(joint_deviation(current, transport)) <= tolerance_rad


def arrival_problem(current: Sequence[float], goal: Sequence[float],
                    tolerance_rad: float) -> str:
    """
    Return why the arm is not at its goal, or '' if every joint is within tolerance (FR-5).

    The Kortex controller reports success at the end of the trajectory time even when the arm
    stopped half-way (F1, lab 25 Nov, 1 and 2 Dec); this check compares the MEASURED joints.

    Parameters
    ----------
    current
        Measured joint angles [rad].
    goal
        Commanded joint angles [rad], same order.
    tolerance_rad
        Allowed deviation per joint [rad] (arm.arrival_tolerance_rad).

    Returns
    -------
    str
        '' when arrived, else e.g. 'arm did not arrive: joint 2 is 12.4 deg from the goal
        (> 2.0 deg) after the controller reported success (FR-5, F1)'.

    Raises
    ------
    ValueError
        If the lengths differ.

    """
    deviation = joint_deviation(current, goal)
    worst = max(range(len(deviation)), key=lambda i: deviation[i])
    if deviation[worst] <= tolerance_rad:
        return ''
    return (f'arm did not arrive: joint {worst + 1} is {math.degrees(deviation[worst]):.1f} deg '
            f'from the goal (> {math.degrees(tolerance_rad):.1f} deg) after the controller '
            'reported success (FR-5, F1)')
