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

from centaurus_base.core.controller import Twist2D, VelocityLimits
from centaurus_base.core.result import Result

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
    # TODO(SD5.3): 1. refuse non-finite or <= 0 values, naming the parameter
    # TODO(SD5.3): 2. refuse values above HARD_MAX_* with both numbers and 'SR-3'
    raise NotImplementedError('SD5.3: check_configured_limits')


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
    # TODO(SD5.3): 1. n = hypot(vx, vy); refuse n > max_linear + COMMAND_SLACK
    # TODO(SD5.3): 2. refuse |wz| > max_angular + COMMAND_SLACK
    raise NotImplementedError('SD5.3: check_command')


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
    # TODO(SD5.3): 1. validate inputs (ValueError)
    # TODO(SD5.3): 2. return factor * (distance_m / v_max + abs(angle_rad) / w_max) + margin_s
    raise NotImplementedError('SD5.3: base_time_limit_s')
