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
Base safety limits: refuse speeds above 0.1 m/s and compute the time limit (SD5.3, SR-3).

Owner role: base motion layer (SD5.3); limit values reviewed by safety (Rico).

What it does:
    * check_configured_limits: refuses a configuration whose limits exceed the hard limits
      (0.1 m/s given by SR-3, 0.1 rad/s proposal) — the node does not start.
    * check_command: final guard on every command before it is published; a command above the
      limit is REFUSED (the node then stops the base and aborts the goal with the reason). Never
      clipped silently (SR-3).
    * base_time_limit_s: time limit 2 * (dist / v_max + angle / omega_max) + 10 s (proposal).

Called by: base_interface_node, motion_backend.CmdVelBackend.
Calls: centaurus_base.core.result, centaurus_base.core.controller (Twist2D).

Units: m/s, rad/s, s.

Deliberately NOT done here: no saturation (controller.py), no acceleration limits.
"""

import math

from centaurus_base.core.controller import Twist2D, VelocityLimits
from centaurus_base.core.result import Ok, Refused, Result

HARD_MAX_LINEAR_MPS = 0.1     # SR-3, given (Ridgeback max 0.1 m/s)
HARD_MAX_ANGULAR_RADPS = 0.1  # proposal for the SR-2 extension (0.1 m/s at 1 m radius)
COMMAND_SLACK = 1e-9          # numerical slack for the command guard


def check_configured_limits(limits: VelocityLimits) -> Result:
    """
    Refuse configured limits above the hard limits.

    Parameters
    ----------
    limits
        Values of base.max_linear_speed_mps and base.max_angular_speed_radps.

    Returns
    -------
        Ok(limits) or Refused('base.max_linear_speed_mps 0.15 m/s > hard limit 0.10 m/s (SR-3)'),
        also for non-positive or non-finite values.

    """
    for name, value, hard in (('base.max_linear_speed_mps', limits.max_linear_mps,
                               HARD_MAX_LINEAR_MPS),
                              ('base.max_angular_speed_radps', limits.max_angular_radps,
                               HARD_MAX_ANGULAR_RADPS)):
        if not (math.isfinite(value) and value > 0.0):
            return Refused(f'{name} = {value} must be a positive number (SR-3)')
        if value > hard + COMMAND_SLACK:
            return Refused(f'{name} {value} > hard limit {hard} (SR-3)')
    return Ok(limits)


def check_command(command: Twist2D, limits: VelocityLimits) -> Result:
    """
    Refuse a velocity command above the limits (norm of vx, vy and |wz|).

    Parameters
    ----------
    command
        Body-frame command about to be published.
    limits
        Active velocity limits.

    Returns
    -------
        Ok(command) or Refused with the measured value and the limit, e.g. 'linear speed 0.113
        m/s > 0.100 m/s (SR-3)'. A diagonal (0.08, 0.08) has norm 0.113 and is refused.

    """
    values = (command.vx, command.vy, command.wz)
    if not all(math.isfinite(v) for v in values):
        return Refused(f'non-finite velocity command {values} (SR-3)')
    linear = math.hypot(command.vx, command.vy)
    if linear > limits.max_linear_mps + COMMAND_SLACK:
        return Refused(f'linear speed {linear:.3f} m/s > {limits.max_linear_mps:.3f} m/s (SR-3)')
    if abs(command.wz) > limits.max_angular_radps + COMMAND_SLACK:
        return Refused(f'yaw rate {abs(command.wz):.3f} rad/s > {limits.max_angular_radps:.3f} '
                       'rad/s (SR-3)')
    return Ok(command)


def base_time_limit_s(distance_m: float, angle_rad: float, limits: VelocityLimits,
                      factor: float = 2.0, margin_s: float = 10.0) -> float:
    """
    Return the time allowed for one base move [s] (proposal, CLAUDE.md §5).

    Parameters
    ----------
    distance_m
        Straight-line distance to the goal [m].
    angle_rad
        Absolute heading change [rad].
    limits
        Velocity limits (v_max, omega_max).
    factor
        Safety factor (base.time_limit_factor, 2.0).
    margin_s
        Additional margin [s] (base.time_limit_margin_s, 10.0).

    Returns
    -------
        factor * (distance_m / v_max + |angle_rad| / omega_max) + margin_s.

    Raises
    ------
    ValueError
        For negative distance or non-positive limits.

    """
    if not (math.isfinite(distance_m) and distance_m >= 0.0):
        raise ValueError(f'distance must be >= 0, got {distance_m}')
    if not math.isfinite(angle_rad):
        raise ValueError(f'angle must be finite, got {angle_rad}')
    if not (limits.max_linear_mps > 0.0 and limits.max_angular_radps > 0.0):
        raise ValueError(f'limits must be positive, got {limits}')
    if not (factor > 0.0 and margin_s >= 0.0):
        raise ValueError(f'factor must be > 0 and margin >= 0, got {factor}, {margin_s}')
    return (factor * (distance_m / limits.max_linear_mps
                      + abs(angle_rad) / limits.max_angular_radps) + margin_s)
