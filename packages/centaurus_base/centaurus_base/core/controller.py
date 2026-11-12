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
Base position controller: saturated P-law on the pose error (SD5.3, FR-4, SR-3).

Owner role: base motion layer (SD5.3). Gains are set from the system identification (S1/S2) and
recorded in the SD5.3 decision record.

Control law (CLAUDE.md §5):
    e = R(theta)^T (p_B - p),  e_theta = wrap(theta_B - theta)
    v = sat(K_p * e, v_max),   omega = sat(K_theta * e_theta, omega_max)
The linear saturation scales the whole (vx, vy) vector so its NORM is <= v_max and its direction is
kept (a diagonal command must not exceed 0.1 m/s).

Called by: motion_backend.CmdVelBackend.
Calls: centaurus_base.core.geometry.

Units: inputs in m / rad, outputs in m/s / rad/s in the BODY frame (TwistStamped.twist.linear.x =
    forward, linear.y = left, angular.z = yaw rate), as required by the Ridgeback twist_mux.

Deliberately NOT done here: no arrival decision (goal_check.py), no limit refusal (limits.py), no
    acceleration ramp (the controller on the robot limits acceleration).
"""

from dataclasses import dataclass

from centaurus_base.core.geometry import Pose2D


@dataclass(frozen=True)
class Twist2D:
    """
    Body-frame velocity command.

    Attributes
    ----------
    vx
        Forward velocity [m/s].
    vy
        Left velocity [m/s].
    wz
        Yaw rate [rad/s], counter-clockwise positive.

    """

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0

    def is_zero(self) -> bool:
        """
        Return True if all three components are exactly 0.0.

        Returns
        -------
        bool
            True if vx, vy and wz are all exactly 0.0.

        """
        return self.vx == 0.0 and self.vy == 0.0 and self.wz == 0.0


ZERO_TWIST = Twist2D()  # the stop command


@dataclass(frozen=True)
class ControllerGains:
    """
    P-gains of the controller.

    Attributes
    ----------
    k_p
        Linear gain [1/s] (base.k_p_linear).
    k_theta
        Angular gain [1/s] (base.k_theta).

    """

    k_p: float
    k_theta: float


@dataclass(frozen=True)
class VelocityLimits:
    """
    Software velocity limits (SR-3).

    Attributes
    ----------
    max_linear_mps
        Maximum linear speed (vector norm) [m/s], <= 0.1.
    max_angular_radps
        Maximum yaw rate [rad/s] (proposal 0.1).

    """

    max_linear_mps: float
    max_angular_radps: float


def saturate_linear(vx: float, vy: float, max_linear_mps: float) -> tuple[float, float]:
    """
    Scale (vx, vy) so that its norm is <= max_linear_mps, keeping the direction.

    Parameters
    ----------
    vx
        Forward velocity [m/s].
    vy
        Left velocity [m/s].
    max_linear_mps
        Maximum norm [m/s].

    Returns
    -------
        (vx, vy) unchanged if the norm is within the limit, else scaled by max / norm.

    """
    # TODO(SD5.3): 1. n = hypot(vx, vy); return (vx, vy) if n <= max
    # TODO(SD5.3): 2. return (vx * max / n, vy * max / n)
    raise NotImplementedError('SD5.3: saturate_linear')


def compute_command(pose: Pose2D, goal: Pose2D, gains: ControllerGains,
                    limits: VelocityLimits) -> Twist2D:
    """
    Compute one velocity command towards the goal.

    Parameters
    ----------
    pose
        Current base pose (world frame, from PoseSource).
    goal
        Base goal (same frame).
    gains
        P-gains.
    limits
        Velocity limits used for saturation.

    Returns
    -------
        Body-frame Twist2D with norm(vx, vy) <= max_linear_mps and |wz| <= max_angular_radps.

    """
    # TODO(SD5.3): 1. ex, ey, eth = geometry.pose_error(pose, goal)
    # TODO(SD5.3): 2. vx, vy = saturate_linear(k_p * ex, k_p * ey, max_linear_mps)
    # TODO(SD5.3): 3. wz = clamp(k_theta * eth, -max_angular, +max_angular)
    # TODO(SD5.3): 4. return Twist2D(vx, vy, wz)
    raise NotImplementedError('SD5.3: compute_command')
