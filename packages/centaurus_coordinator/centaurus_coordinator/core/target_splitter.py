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
Target splitter: end-effector target -> base goal + arm target (SD5.4, FR-3, FR-7).

Owner role: target decomposition (SD5.4). Geometric baseline from appendix B10 (CLAUDE.md §5):

    1. Reachability check first (height band and arm reach at the stand-off); refuse WITH A REASON.
    2. Approach direction u = unit vector from the base start position to the target floor
       projection; base heading theta_B = atan2(u_y, u_x).
    3. Base goal p_B = p_T,xy - d * u - R(theta_B) * t, where d = stand-off arm base -> target and
       t = horizontal position of the arm base on the plate relative to the base centre
       (splitter.arm_base_x_m / arm_base_y_m, from Jean's assembly Assem39 — open).
    4. AFTER the base stopped: arm target = inverse(T_task->base * T_base->armbase) * p_T using the
       MEASURED base pose (FR-7), then IK in centaurus_arm (ComputeArmGoal).
    The arm base height above the floor = Ridgeback top surface + t_mount (25 mm plate, decided
    10 Nov). Rotation about the tool axis is free.

Called by: task_runner (VALIDATE and before ARM_REACH).
Calls: centaurus_coordinator.core.result, centaurus_coordinator.core.task_frame (Pose2D).

Frames and units: inputs in the task frame [m], tool axis unit vector; outputs: base goal in the
    task frame, arm target in the ARM BASE frame (x forward, y left, z up of the arm base) [m].

Base-only targets (ExecuteTask mode 'base_only', ADR-015) are not split: base_only_target()
    only checks and converts the pose into a BaseOnlyTarget.

Deliberately NOT done here: no IK (centaurus_arm), no collision check (MoveIt, FR-6), no
    optimisation of candidate base poses (extension F2, research, only after M6).
"""

from collections.abc import Mapping
from dataclasses import dataclass
import math
from typing import Any

from centaurus_coordinator.core.result import Ok, Refused, Result
from centaurus_coordinator.core.task_frame import Pose2D

UNIT_TOLERANCE = 1e-6  # allowed | |tool_axis| - 1 |
MIN_APPROACH_DISTANCE_M = 1e-6  # below this the approach direction is undefined
MODE_FULL = ''  # ExecuteTask.mode of the full task (FR-7), the default
MODE_BASE_ONLY = 'base_only'  # ExecuteTask.mode of a base-only task (ADR-015)
BASE_ONLY_Z_TOLERANCE_M = 1e-3  # allowed |z| of a base_only target (floor, ADR-015)
BASE_ONLY_TILT_TOLERANCE_DEG = 1.0  # allowed tilt of a base_only heading quaternion (ADR-015)


@dataclass(frozen=True)
class TaskTarget:
    """
    End-effector target in the task frame.

    Attributes
    ----------
    position_m
        Target end-effector centre (x, y, z) [m] in the task frame.
    tool_axis
        Desired tool axis (x, y, z), unit vector, task frame.

    """

    position_m: tuple[float, float, float]
    tool_axis: tuple[float, float, float]


@dataclass(frozen=True)
class BaseOnlyTarget:
    """
    Base goal of a base-only task in the task frame (ExecuteTask mode 'base_only', ADR-015).

    No splitting: the pose is the base_link goal itself. The arm stays in the transport
    posture, so there is no reach check.

    Attributes
    ----------
    pose
        base_link goal (x, y [m], heading [rad]) in the task frame.

    """

    pose: Pose2D


def base_only_target(position_m: tuple[float, float, float],
                     quaternion: tuple[float, float, float, float]) -> Result:
    """
    Turn an ExecuteTask base_only target pose into a BaseOnlyTarget, or refuse it (ADR-015).

    A base-only target lies on the floor and only turns about z. A height or a tilt means the
    sender probably mixed it up with an end-effector target, so it is refused with a reason
    instead of being flattened silently (SR-3 spirit: refuse, never clip).

    Parameters
    ----------
    position_m
        Target position (x, y, z) [m] in the task frame; z must be 0 (floor).
    quaternion
        Target orientation (x, y, z, w), unit quaternion (checked by the caller); rotation
        about z only.

    Returns
    -------
        Ok(BaseOnlyTarget) or Refused with the reason, e.g. 'base_only target height 0.50 m:
        a base goal lies on the floor (z = 0, ADR-015)'.

    """
    x, y, z = (float(v) for v in position_m)
    if not all(math.isfinite(v) for v in (x, y, z)):
        return Refused('base_only target position is not finite (ADR-015)')
    if not abs(z) <= BASE_ONLY_Z_TOLERANCE_M:
        return Refused(f'base_only target height {z:.2f} m: a base goal lies on the floor '
                       '(z = 0, ADR-015)')
    qx, qy, qz, qw = (float(v) for v in quaternion)
    # local +z axis of the quaternion; its angle to the world +z is the tilt
    up = 1.0 - 2.0 * (qx * qx + qy * qy)
    tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, up))))
    if not tilt_deg <= BASE_ONLY_TILT_TOLERANCE_DEG:
        return Refused(f'base_only target orientation tilted {tilt_deg:.1f} deg: a base heading '
                       'is a rotation about z only (ADR-015)')
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return Ok(BaseOnlyTarget(Pose2D(x, y, yaw)))


@dataclass(frozen=True)
class SplitterConfig:
    """
    Geometry parameters (common.yaml, splitter.*).

    Attributes
    ----------
    standoff_m
        d, horizontal distance arm base -> target [m] (0.5 start value, proposal).
    arm_base_x_m
        Arm base x on the plate relative to the base centre [m] (open).
    arm_base_y_m
        Arm base y on the plate relative to the base centre [m] (open).
    arm_base_height_m
        Arm base height above the floor [m] = splitter.ridgeback_top_height_m +
        splitter.t_mount_m (0.025); task_server computes it from the two parameters.
    reach_m
        Arm reach from the arm base [m] (Gen3 0.902, given).
    z_min_m
        Lowest allowed target height above the floor [m] (proposal).
    z_max_m
        Highest allowed target height above the floor [m] (proposal).

    """

    standoff_m: float
    arm_base_x_m: float
    arm_base_y_m: float
    arm_base_height_m: float
    reach_m: float
    z_min_m: float
    z_max_m: float


def splitter_config_from(params: Mapping[str, Any]) -> SplitterConfig:
    """
    Build the SplitterConfig from flat splitter.* parameters (task_server and the stations tool).

    Parameters
    ----------
    params
        Flat dotted parameters (common.yaml + <target>.yaml).

    Returns
    -------
    SplitterConfig
        Arm base height = splitter.ridgeback_top_height_m + splitter.t_mount_m.

    Raises
    ------
    KeyError
        If a splitter parameter is missing (never filled in silently).

    """
    return SplitterConfig(
        standoff_m=float(params['splitter.standoff_m']),
        arm_base_x_m=float(params['splitter.arm_base_x_m']),
        arm_base_y_m=float(params['splitter.arm_base_y_m']),
        arm_base_height_m=float(params['splitter.ridgeback_top_height_m'])
        + float(params['splitter.t_mount_m']),
        reach_m=float(params['splitter.reach_m']),
        z_min_m=float(params['splitter.z_min_m']),
        z_max_m=float(params['splitter.z_max_m']))


def check_reachability(target: TaskTarget, config: SplitterConfig) -> Result:
    """
    Refuse targets the arm cannot reach from the stand-off pose (FR-3).

    Parameters
    ----------
    target
        Target in the task frame.
    config
        Geometry parameters.

    Returns
    -------
        Ok(target) or Refused with the violated limit and the values, e.g. 'target height 1.60 m
        outside the band 0.20 .. 1.20 m (FR-3)' or 'distance from arm base 0.95 m > reach
        0.90 m (FR-3)'. Bounds are inclusive. A tool axis that is not a unit vector is refused too.

    """
    # Comparisons are written as "not <allowed>" so that NaN is always refused.
    norm = math.hypot(*target.tool_axis)
    if not abs(norm - 1.0) <= UNIT_TOLERANCE:
        return Refused(f'tool axis length {norm:.3f} is not a unit vector (FR-3)')
    z = target.position_m[2]
    if not config.z_min_m <= z <= config.z_max_m:
        return Refused(f'target height {z:.2f} m outside the band '
                       f'{config.z_min_m:.2f} .. {config.z_max_m:.2f} m (FR-3)')
    distance = math.hypot(config.standoff_m, z - config.arm_base_height_m)
    if not distance <= config.reach_m:
        return Refused(f'distance from arm base {distance:.2f} m > reach '
                       f'{config.reach_m:.2f} m (FR-3)')
    return Ok(target)


def approach_direction(start: Pose2D, target: TaskTarget) -> Result:
    """
    Return Ok((u_x, u_y)): unit vector from the base start position to the target projection.

    Parameters
    ----------
    start
        Base pose at task start (task frame).
    target
        Target in the task frame.

    Returns
    -------
        Ok(unit vector) or Refused('target directly above the base start position') when the
        horizontal distance is < 1e-6 m (direction undefined).

    """
    dx = target.position_m[0] - start.x
    dy = target.position_m[1] - start.y
    n = math.hypot(dx, dy)
    if not n >= MIN_APPROACH_DISTANCE_M:
        return Refused('target directly above the base start position: approach direction '
                       'undefined (FR-3)')
    return Ok((dx / n, dy / n))


def compute_base_goal(target: TaskTarget, start: Pose2D, config: SplitterConfig) -> Result:
    """
    Return Ok(Pose2D base goal in the task frame) or Refused (FR-3).

    Parameters
    ----------
    target
        Target in the task frame (already reachability-checked or not: checked again).
    start
        Base pose at task start in the task frame.
    config
        Geometry parameters.

    Returns
    -------
        Ok(Pose2D(x, y, theta_B)) with p_B = p_T,xy - d * u - R(theta_B) * t, or the Refused from
        check_reachability / approach_direction.

    """
    reachable = check_reachability(target, config)
    if not reachable.ok:
        return reachable
    direction = approach_direction(start, target)
    if not direction.ok:
        return direction
    ux, uy = direction.value
    theta = math.atan2(uy, ux)
    c, s = math.cos(theta), math.sin(theta)
    tx = c * config.arm_base_x_m - s * config.arm_base_y_m
    ty = s * config.arm_base_x_m + c * config.arm_base_y_m
    px, py = target.position_m[0], target.position_m[1]
    return Ok(Pose2D(px - config.standoff_m * ux - tx, py - config.standoff_m * uy - ty, theta))


def target_in_arm_base_frame(target: TaskTarget, measured_base: Pose2D,
                             config: SplitterConfig) -> tuple[tuple[float, float, float],
                                                              tuple[float, float, float]]:
    """
    Transform the target into the arm base frame using the MEASURED base pose (FR-7).

    Parameters
    ----------
    target
        Target in the task frame.
    measured_base
        Pose where the base actually stopped, task frame (MoveBase result converted with
        task_frame.odom_to_task, ADR-007).
    config
        Geometry parameters (arm base offset on the plate, arm base height).

    Returns
    -------
        (position_m, tool_axis) in the arm base frame.

    """
    c, s = math.cos(measured_base.yaw), math.sin(measured_base.yaw)
    arm_x = measured_base.x + c * config.arm_base_x_m - s * config.arm_base_y_m
    arm_y = measured_base.y + s * config.arm_base_x_m + c * config.arm_base_y_m
    dx = target.position_m[0] - arm_x
    dy = target.position_m[1] - arm_y
    dz = target.position_m[2] - config.arm_base_height_m
    ax, ay, az = target.tool_axis
    # Rotation by -yaw (the arm base frame has the heading of the base; flat floor: z unchanged).
    return ((c * dx + s * dy, -s * dx + c * dy, dz), (c * ax + s * ay, -s * ax + c * ay, az))


def arm_base_to_task(position_m: tuple[float, float, float], tool_axis: tuple[float, float, float],
                     measured_base: Pose2D, config: SplitterConfig
                     ) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """
    Transform a pose from the arm base frame into the task frame (inverse of the function above).

    Parameters
    ----------
    position_m
        Position (x, y, z) [m] in the arm base frame, e.g. the achieved end effector (FK).
    tool_axis
        Direction (unit vector) in the arm base frame.
    measured_base
        Pose where the base actually stopped, task frame (same pose the arm goal was computed
        from, FR-7).
    config
        Geometry parameters (arm base offset on the plate, arm base height).

    Returns
    -------
        (position_m, tool_axis) in the task frame.

    """
    c, s = math.cos(measured_base.yaw), math.sin(measured_base.yaw)
    arm_x = measured_base.x + c * config.arm_base_x_m - s * config.arm_base_y_m
    arm_y = measured_base.y + s * config.arm_base_x_m + c * config.arm_base_y_m
    px, py, pz = position_m
    ax, ay, az = tool_axis
    # Rotation by +yaw (flat floor: z unchanged), then the arm base position.
    return ((arm_x + c * px - s * py, arm_y + s * px + c * py, pz + config.arm_base_height_m),
            (c * ax - s * ay, s * ax + c * ay, az))


def tool_axis_angles_deg(axis: tuple[float, float, float]) -> tuple[float, float]:
    """
    Return (heading, tilt) of a tool axis in degrees, for the VR-2 orientation check.

    Parameters
    ----------
    axis
        Tool axis (x, y, z), any length > 0, in a frame whose z axis points up (task frame or arm
        base frame on a flat floor).

    Returns
    -------
        heading = atan2(y, x) in (-180, 180] (NaN for a vertical axis, where it is undefined);
        tilt = angle to the XY plane in [-90, 90] (negative = pointing down).

    Raises
    ------
    ValueError
        If the axis has zero length.

    """
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if not norm > 0.0:
        raise ValueError('tool axis has zero length')
    horizontal = math.hypot(x, y) / norm
    heading = math.degrees(math.atan2(y, x)) if horizontal > 1e-6 else math.nan
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, z / norm))))
    return heading, tilt


def end_effector_error(achieved_position_m: tuple[float, float, float],
                       achieved_tool_axis: tuple[float, float, float],
                       target: TaskTarget) -> tuple[float, float]:
    """
    Return (position error [m], tool-axis angle error [deg]) — the logged self-estimate.

    Parameters
    ----------
    achieved_position_m
        End-effector position from odometry + forward kinematics, task frame.
    achieved_tool_axis
        Achieved tool axis, unit vector, task frame.
    target
        The task target.

    Returns
    -------
        Euclidean distance [m] and angle between the axes [deg] (rotation about the axis ignored).
        This is NOT the acceptance measurement (external, CLAUDE.md §6).

    """
    position_error = math.dist(achieved_position_m, target.position_m)
    dot = sum(a * b for a, b in zip(achieved_tool_axis, target.tool_axis))
    angle_error = math.degrees(math.acos(max(-1.0, min(1.0, dot))))
    return position_error, angle_error
