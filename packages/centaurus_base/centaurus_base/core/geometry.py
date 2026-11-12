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
Planar geometry helpers for the base motion layer (SD5.3, FR-4).

Owner role: base motion layer (SD5.3).

What it does:
    Pose2D data type, angle wrapping to (-pi, pi], rotation between the world (odometry / task)
    frame and the base body frame, pose errors and quaternion -> yaw.

Called by: controller.py, goal_check.py, pose_source.py, motion_backend.py, base_interface_node.
Calls: math only.

Frames and units: metres and radians. World frame = frame of the pose (odometry or task frame),
    body frame = base_link convention: x forward, y left, z up. Positive yaw = counter-clockwise.

Deliberately NOT done here: no 3D transforms, no tf2 (frames are fixed by the caller).
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Pose2D:
    """
    Planar pose of the base reference point.

    Attributes
    ----------
    x
        Position x [m] in the world frame.
    y
        Position y [m] in the world frame.
    yaw
        Heading [rad] in the world frame (any value; use wrap_angle for comparisons).

    """

    x: float
    y: float
    yaw: float


def wrap_angle(angle_rad: float) -> float:
    """
    Wrap an angle to the half-open interval (-pi, pi].

    Parameters
    ----------
    angle_rad
        Any angle [rad].

    Returns
    -------
        Equivalent angle in (-pi, pi]; wrap_angle(-pi) == pi, wrap_angle(3 * pi) == pi.

    """
    # TODO(SD5.3): 1. a = math.fmod(angle_rad + math.pi, 2 * math.pi); if a <= 0: a += 2 * pi
    # TODO(SD5.3): 2. return a - math.pi (check the boundaries -pi -> pi with the tests)
    raise NotImplementedError('SD5.3: wrap_angle')


def world_to_body(dx: float, dy: float, yaw_rad: float) -> tuple[float, float]:
    """
    Rotate a world-frame vector into the body frame: R(yaw)^T * (dx, dy).

    Parameters
    ----------
    dx
        World x component [m].
    dy
        World y component [m].
    yaw_rad
        Current base heading [rad].

    Returns
    -------
        (forward, left) components [m] in the body frame.

    """
    # TODO(SD5.3): 1. c, s = cos(yaw), sin(yaw)
    # TODO(SD5.3): 2. return (c * dx + s * dy, -s * dx + c * dy)
    raise NotImplementedError('SD5.3: world_to_body')


def body_to_world(fx: float, fy: float, yaw_rad: float) -> tuple[float, float]:
    """
    Rotate a body-frame vector into the world frame: R(yaw) * (fx, fy).

    Parameters
    ----------
    fx
        Forward component [m] (or [m/s]).
    fy
        Left component [m] (or [m/s]).
    yaw_rad
        Current base heading [rad].

    Returns
    -------
        (x, y) components in the world frame.

    """
    # TODO(SD5.3): 1. return (c * fx - s * fy, s * fx + c * fy)
    raise NotImplementedError('SD5.3: body_to_world')


def pose_error(pose: Pose2D, goal: Pose2D) -> tuple[float, float, float]:
    """
    Return the goal error seen from the robot: (e_forward [m], e_left [m], e_yaw [rad]).

    e = R(theta)^T (p_goal - p) and e_yaw = wrap(theta_goal - theta) (CLAUDE.md §5); e_yaw is the
    short way round, e.g. goal yaw 3.1 and pose yaw -3.1 give about -0.083 rad.

    Parameters
    ----------
    pose
        Current pose (world frame).
    goal
        Goal pose (same world frame).

    Returns
    -------
        Body-frame position error and wrapped heading error.

    """
    # TODO(SD5.3): 1. ex, ey = world_to_body(goal.x - pose.x, goal.y - pose.y, pose.yaw)
    # TODO(SD5.3): 2. return ex, ey, wrap_angle(goal.yaw - pose.yaw)
    raise NotImplementedError('SD5.3: pose_error')


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """
    Return the yaw [rad] in (-pi, pi] of a quaternion (planar robot: roll and pitch ignored).

    Parameters
    ----------
    x
        Quaternion x component.
    y
        Quaternion y component.
    z
        Quaternion z component.
    w
        Quaternion w component.

    Returns
    -------
    float
        Yaw [rad] in (-pi, pi].

    """
    # TODO(SD5.3): 1. return atan2(2 (w z + x y), 1 - 2 (y^2 + z^2))
    raise NotImplementedError('SD5.3: yaw_from_quaternion')
