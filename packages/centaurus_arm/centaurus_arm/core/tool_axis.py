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
Tool-axis orientations for the IK: quaternion from tool axis + free roll (SD5.2, FR-3, FR-6).

Owner role: arm motion layer (Lartey).

What it does:
    The task fixes only the tool axis; the rotation about it (joint 7) is free (decided 10 Nov).
    A pose IK (MoveIt GetPositionIK) needs a full orientation, so the caller tries several roll
    angles about the tool axis. MoveIt gate 17 Nov (docs/2026-11-17_moveit_gate.md): one fixed
    roll solved 75-90 % of reachable targets with KDL, 8 roll angles solved 120 of 120.

Called by: centaurus_arm.moveit_ik_backend.MoveItIkBackend; tests.
Calls: nothing (pure Python, math only).

Frames and units: the tool axis is the +z axis of the tip link (arm.tip_link,
    arm_0_end_effector_link in the sim; checked 17 Nov with compute_fk: all-zero joints give
    tip z = arm base +z). Quaternions are (x, y, z, w), unit length. Angles in radians.

Deliberately NOT done here: no ROS messages, no IK, no frame transformation.
"""

from collections.abc import Sequence
import math

Quaternion = tuple[float, float, float, float]

_MIN_NORM = 1e-9


def normalised(axis: Sequence[float]) -> tuple[float, float, float]:
    """
    Return the axis scaled to unit length.

    Parameters
    ----------
    axis
        Direction (x, y, z), any non-zero length.

    Returns
    -------
    tuple[float, float, float]
        Unit vector in the same direction.

    Raises
    ------
    ValueError
        If the axis does not have 3 components or is (almost) zero.

    """
    if len(axis) != 3:
        raise ValueError(f'tool axis needs 3 components, got {len(axis)}')
    norm = math.sqrt(sum(c * c for c in axis))
    if norm < _MIN_NORM:
        raise ValueError('tool axis has zero length')
    return (axis[0] / norm, axis[1] / norm, axis[2] / norm)


def quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    """
    Return the Hamilton product a * b.

    Parameters
    ----------
    a
        Left quaternion (x, y, z, w).
    b
        Right quaternion (x, y, z, w).

    Returns
    -------
    Quaternion
        Product (x, y, z, w); applies b first, then a.

    """
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def z_axis(quaternion: Quaternion) -> tuple[float, float, float]:
    """
    Return the +z axis of the frame rotated by the quaternion.

    Parameters
    ----------
    quaternion
        Unit quaternion (x, y, z, w).

    Returns
    -------
    tuple[float, float, float]
        Third column of the rotation matrix (the tool axis for a tip-link orientation).

    """
    x, y, z, w = quaternion
    return (2.0 * (x * z + w * y), 2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + y * y))


def quaternion_for_tool_axis(axis: Sequence[float], roll_rad: float = 0.0) -> Quaternion:
    """
    Return an orientation whose +z axis is the tool axis, turned by roll_rad about it.

    The base orientation is the shortest rotation from +z onto the axis; for an axis pointing
    straight down (-z) it is a half turn about +x. The roll is applied about the new z axis.

    Parameters
    ----------
    axis
        Tool axis (x, y, z) in the request frame; normalised here.
    roll_rad
        Rotation about the tool axis [rad]; free for the task (decided 10 Nov).

    Returns
    -------
    Quaternion
        Unit quaternion (x, y, z, w).

    Raises
    ------
    ValueError
        If the axis is not a valid direction.

    """
    ux, uy, uz = normalised(axis)
    # rotation axis (0, 0, 1) x u, angle acos(uz); half-angle form without trigonometry
    base = (-uy, ux, 0.0, 1.0 + uz)
    norm = math.sqrt(sum(c * c for c in base))
    if norm < _MIN_NORM:  # u = -z exactly: any half turn about a horizontal axis
        base = (1.0, 0.0, 0.0, 0.0)
    else:
        base = tuple(c / norm for c in base)
    roll = (0.0, 0.0, math.sin(roll_rad / 2.0), math.cos(roll_rad / 2.0))
    return quaternion_multiply(base, roll)


def roll_candidates(count: int) -> tuple[float, ...]:
    """
    Return count roll angles evenly spaced over one turn, starting at 0.

    Parameters
    ----------
    count
        Number of angles (>= 1); 8 gives 45 degree steps (MoveIt gate 17 Nov).

    Returns
    -------
    tuple[float, ...]
        Roll angles [rad] in [0, 2 pi).

    Raises
    ------
    ValueError
        If count < 1.

    """
    if count < 1:
        raise ValueError(f'roll sample count must be >= 1, got {count}')
    return tuple(2.0 * math.pi * k / count for k in range(count))


def angle_between_deg(a: Sequence[float], b: Sequence[float]) -> float:
    """
    Return the angle between two directions in degrees.

    Parameters
    ----------
    a
        First direction (x, y, z), non-zero.
    b
        Second direction (x, y, z), non-zero.

    Returns
    -------
    float
        Angle in [0, 180] degrees.

    """
    ua, ub = normalised(a), normalised(b)
    dot = sum(x * y for x, y in zip(ua, ub))
    return math.degrees(math.acos(max(-1.0, min(1.0, dot))))
