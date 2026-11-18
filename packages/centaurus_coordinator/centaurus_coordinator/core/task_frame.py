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
import math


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
    if not front_tip_offset_m >= 0.0:  # written so that NaN is refused too
        raise ValueError(f'front_tip_offset_m must be >= 0, got {front_tip_offset_m}')
    yaw = start_base_pose.yaw
    return TaskFrame(Pose2D(start_base_pose.x + math.cos(yaw) * front_tip_offset_m,
                            start_base_pose.y + math.sin(yaw) * front_tip_offset_m,
                            _wrap(yaw)))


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
    origin = frame.origin
    dx, dy = pose.x - origin.x, pose.y - origin.y
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    return Pose2D(c * dx + s * dy, -s * dx + c * dy, _wrap(pose.yaw - origin.yaw))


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
    origin = frame.origin
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    return Pose2D(origin.x + c * pose.x - s * pose.y, origin.y + s * pose.x + c * pose.y,
                  _wrap(pose.yaw + origin.yaw))


def _wrap(angle: float) -> float:
    """
    Wrap an angle to (-pi, pi].

    Parameters
    ----------
    angle
        Angle [rad].

    Returns
    -------
    float
        The same direction in (-pi, pi] [rad].

    """
    wrapped = math.remainder(angle, 2.0 * math.pi)  # in [-pi, pi]
    return math.pi if wrapped == -math.pi else wrapped
