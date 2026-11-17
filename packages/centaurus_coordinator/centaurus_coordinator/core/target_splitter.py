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

Deliberately NOT done here: no IK (centaurus_arm), no collision check (MoveIt, FR-6), no
    optimisation of candidate base poses (extension F2, research, only after M6).
"""

from dataclasses import dataclass

from centaurus_coordinator.core.result import Result
from centaurus_coordinator.core.task_frame import Pose2D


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
    # TODO(SD5.4): 1. refuse non-unit tool axis (|norm - 1| > 1e-6)
    # TODO(SD5.4): 2. refuse z outside [z_min_m, z_max_m]
    # TODO(SD5.4): 3. r = hypot(standoff_m, z - arm_base_height_m); refuse r > reach_m
    # TODO(SD5.4): 4. return Ok(target)
    raise NotImplementedError('SD5.4: check_reachability')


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
    # TODO(SD5.4): 1. dx, dy = target.x - start.x, target.y - start.y; n = hypot
    # TODO(SD5.4): 2. refuse n < 1e-6; return Ok((dx / n, dy / n))
    raise NotImplementedError('SD5.4: approach_direction')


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
    # TODO(SD5.4): 1. result = check_reachability(...); return it if refused
    # TODO(SD5.4): 2. u = approach_direction(...); theta = atan2(u_y, u_x)
    # TODO(SD5.4): 3. t = (arm_base_x_m, arm_base_y_m) rotated by theta
    # TODO(SD5.4): 4. return Ok(Pose2D(p_T,x - d u_x - t_x, p_T,y - d u_y - t_y, theta))
    raise NotImplementedError('SD5.4: compute_base_goal')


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
    # TODO(SD5.4): 1. arm base position in task frame = measured_base.xy + R(yaw) * t,
    #              z = arm_base_height_m
    # TODO(SD5.4): 2. delta = p_T - arm_base; rotate delta.xy and the tool axis xy by -yaw
    # TODO(SD5.4): 3. return ((dx', dy', dz), (ax', ay', az))
    raise NotImplementedError('SD5.4: target_in_arm_base_frame')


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
    # TODO(SD5.4): 1. math.dist(achieved, target.position_m)
    # TODO(SD5.4): 2. degrees(acos(clamp(dot(achieved_axis, target.tool_axis), -1, 1)))
    raise NotImplementedError('SD5.4: end_effector_error')
