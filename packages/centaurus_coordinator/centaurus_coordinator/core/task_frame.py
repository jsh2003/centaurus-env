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
Task frame: fixed at task start, origin on the floor below the Ridgeback front tip (SD5.4).

Owner role: target decomposition (SD5.4).

Definition (agreed 9-10 Nov, CLAUDE.md §6):
    Origin on the FLOOR below the front tip of the Ridgeback at the START pose; x forward, y left,
    z up. Fixed when the task starts; it does not move with the robot. Targets (ExecuteTask) are
    expressed in it and the base goal is computed in it. origin_xy = base_xy + R(yaw) *
    (front_tip_offset_m, 0), origin_yaw = base yaw, origin_z = floor.

Who knows the task frame (ADR-007): only the coordinator. base_interface works in its odometry
    frame, so the task runner converts the base goal with task_to_odom before MoveBase and the
    measured stop pose with odom_to_task after it.

Called by: task_runner (fix at start, convert odometry poses), target_splitter.
Calls: math only.

Frames and units: odometry frame = frame of BaseStatus / PoseSource; metres, radians.

Deliberately NOT done here: no tf2 broadcast (optional in the node), no external measurement.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    """
    Planar pose.

    Attributes
    ----------
    x
        x [m].
    y
        y [m].
    yaw
        Heading [rad].

    """

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class TaskFrame:
    """
    Task frame origin expressed in the odometry frame.

    Attributes
    ----------
    origin
        Origin position and heading in the odometry frame [m, rad].

    """

    origin: Pose2D


def fix_task_frame(start_base_pose: Pose2D, front_tip_offset_m: float) -> TaskFrame:
    """
    Create the task frame from the base pose at task start.

    Parameters
    ----------
    start_base_pose
        Base reference pose in the odometry frame at task start.
    front_tip_offset_m
        Distance base reference point -> front tip along base x [m]
        (splitter.front_tip_offset_m, from the URDF, TODO VERIFY).

    Returns
    -------
        TaskFrame whose origin lies front_tip_offset_m ahead of the base, same heading.

    Raises
    ------
    ValueError
        If front_tip_offset_m is negative.

    """
    # TODO(SD5.4): 1. refuse negative offset
    # TODO(SD5.4): 2. ox = x + cos(yaw) * offset, oy = y + sin(yaw) * offset; yaw unchanged
    raise NotImplementedError('SD5.4: fix_task_frame')


def odom_to_task(pose: Pose2D, frame: TaskFrame) -> Pose2D:
    """
    Express an odometry-frame pose in the task frame (yaw wrapped to (-pi, pi]).

    Parameters
    ----------
    pose
        Pose in the odometry frame [m, rad].
    frame
        Task frame fixed at task start.

    Returns
    -------
    Pose2D
        The pose in the task frame, yaw wrapped to (-pi, pi].

    """
    # TODO(SD5.4): 1. d = pose - origin; rotate by -origin.yaw; yaw = wrap(pose.yaw - origin.yaw)
    raise NotImplementedError('SD5.4: odom_to_task')


def task_to_odom(pose: Pose2D, frame: TaskFrame) -> Pose2D:
    """
    Express a task-frame pose in the odometry frame (inverse of odom_to_task).

    Parameters
    ----------
    pose
        Pose in the task frame [m, rad].
    frame
        Task frame fixed at task start.

    Returns
    -------
    Pose2D
        The pose in the odometry frame, yaw wrapped to (-pi, pi].

    """
    # TODO(SD5.4): 1. rotate by +origin.yaw, add origin; yaw = wrap(pose.yaw + origin.yaw)
    raise NotImplementedError('SD5.4: task_to_odom')
