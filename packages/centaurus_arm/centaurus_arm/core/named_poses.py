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
Load, validate and select named arm poses such as 'transport' and 'home' (SD5.2, SR-6, VR-1).

Owner role: arm motion layer (Lartey).

What it does:
    Converts the parameter block arm.named_poses (from centaurus_bringup/config/named_poses.yaml)
    into NamedPose objects, checks shape and values, and selects a pose by name for a MoveArm goal.

Called by: arm_interface_node (MoveArm goals with named_pose set), transport_check (via the
    'transport' pose).
Calls: centaurus_arm.core.result.

Inputs/outputs: joint angles in radians, joint order joint_1 .. joint_7 of the Kinova Gen3.

Deliberately NOT done here:
    No joint-limit check (limits.py), no ROS parameter access (the node passes a plain dict), no
    collision check. Poses are refused while arm.named_poses_verified is false, so placeholder
    values can never move the arm (VR-1: every pose is checked in the Digital Twin first).

Units and frames: joint angles [rad], joint order joint_1 .. joint_7.
"""

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math

from centaurus_arm.core.result import Ok, Refused, Result

REQUIRED_POSES = ('transport', 'home')  # poses every config must define (SR-6 needs 'transport')


@dataclass(frozen=True)
class NamedPose:
    """
    A named joint configuration.

    Attributes
    ----------
    name
        Pose name, e.g. 'transport'.
    positions
        Joint angles [rad], one per joint, joint order joint_1 .. joint_n.

    """

    name: str
    positions: tuple[float, ...]


def load_named_poses(raw: Mapping[str, Sequence[float]],
                     joint_count: int = 7) -> dict[str, NamedPose]:
    """
    Validate the raw parameter mapping and build NamedPose objects.

    Parameters
    ----------
    raw
        Mapping pose name -> joint angles [rad], e.g. {'transport': [0.0, ...]}.
    joint_count
        Expected number of joints (7 for the Gen3).

    Returns
    -------
        Dict pose name -> NamedPose.

    Raises
    ------
    ValueError
        If a pose has the wrong number of joints, contains a non-finite value, or a
        pose from REQUIRED_POSES is missing. The message names the pose.

    """
    missing = [name for name in REQUIRED_POSES if name not in raw]
    if missing:
        raise ValueError(f"named pose(s) {', '.join(missing)} missing (required: "
                         f"{', '.join(REQUIRED_POSES)})")
    poses = {}
    for name, values in raw.items():
        values = list(values)
        if len(values) != joint_count:
            raise ValueError(f"named pose '{name}' has {len(values)} joints, expected "
                             f'{joint_count}')
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
            raise ValueError(f"named pose '{name}' contains a non-finite value: {values}")
        poses[name] = NamedPose(name, tuple(float(v) for v in values))
    return poses


def select_pose(poses: Mapping[str, NamedPose], name: str, poses_verified: bool) -> Result:
    """
    Select a pose for a MoveArm goal.

    Parameters
    ----------
    poses
        Output of load_named_poses().
    name
        Requested pose name from MoveArm.Goal.named_pose.
    poses_verified
        Value of arm.named_poses_verified (true only after the poses were checked
        in the Digital Twin, VR-1).

    Returns
    -------
        Ok(NamedPose) or Refused(reason) — unknown name (reason lists the known names) or
        unverified poses (reason mentions VR-1).

    """
    if not poses_verified:
        return Refused('named poses not verified in the Digital Twin (VR-1): set '
                       'arm.named_poses_verified for this target')
    if name not in poses:
        return Refused(f"unknown named pose '{name}', known: {', '.join(sorted(poses))}")
    return Ok(poses[name])
