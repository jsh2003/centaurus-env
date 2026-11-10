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
Sysid: generate and record the S1-S5 command profiles in sim and on R100-0135 (SD5.3).

Owner role: base motion layer (SD5.3) with Hof (real Ridgeback).

What it does:
    Builds the same velocity command profiles for sim and hardware (CLAUDE.md §6):
    S1 steps per axis (0.05 / 0.1 m/s in x and y, 0.05 / 0.1 rad/s yaw), S2 cross-coupling (pure x,
    y, yaw), S3 drift vs external reference, S4 latency, S5 arm commanded vs reached. Publishes
    them on the twist_mux input <base.cmd_vel_topic> while `ros2 bag record` runs.

Called by: a human, `ros2 run centaurus_tests record_profiles --target sim --profile S1`.
Calls: rclpy publisher on base.cmd_vel_topic (geometry_msgs/msg/TwistStamped); never
    platform/cmd_vel.

Units: m/s, rad/s, s.

Deliberately NOT done here:
    No analysis (analyse_steps.py), no speeds above 0.1 m/s / 0.1 rad/s (SR-3 refused with reason).
"""

from dataclasses import dataclass

HARD_MAX_LINEAR_MPS = 0.1   # SR-3 hard limit, given
HARD_MAX_ANGULAR_RADPS = 0.1  # proposal for SR-2 extension (CLAUDE.md §5)


@dataclass(frozen=True)
class ProfileSegment:
    """
    One constant-velocity segment.

    Attributes
    ----------
    duration_s
        Segment length [s].
    vx
        Forward velocity [m/s] (body frame).
    vy
        Left velocity [m/s] (body frame).
    wz
        Yaw rate [rad/s].

    """

    duration_s: float
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


def step_profile(axis: str, amplitude: float, hold_s: float = 5.0,
                 rest_s: float = 3.0) -> list[ProfileSegment]:
    """
    Return rest - step - rest segments for one axis (S1/S2).

    Parameters
    ----------
    axis
        'x', 'y' or 'yaw'.
    amplitude
        Step height [m/s] or [rad/s]; must not exceed the hard limits.
    hold_s
        Step duration [s].
    rest_s
        Zero-velocity time before and after [s].

    Returns
    -------
        Three ProfileSegments.

    Raises
    ------
    ValueError
        Unknown axis, or amplitude above the limit (refused with reason, SR-3).

    """
    # TODO(SD5.3): 1. validate axis in {'x', 'y', 'yaw'}
    # TODO(SD5.3): 2. refuse |amplitude| > HARD_MAX_* with a ValueError naming the limit
    # TODO(SD5.3): 3. return [rest, step on the axis, rest]
    raise NotImplementedError('SD5.3: step_profile')


def profile_set(name: str) -> list[ProfileSegment]:
    """
    Return the complete segment list for 'S1', 'S2' or 'S4' (S3/S5 are manual procedures).

    Parameters
    ----------
    name
        'S1', 'S2' or 'S4'.

    Returns
    -------
    list[ProfileSegment]
        Segments of the profile in order.

    Raises
    ------
    ValueError
        For an unknown profile name.

    """
    # TODO(SD5.3): 1. S1: step_profile for x, y at 0.05 and 0.1 m/s, yaw at 0.05 and 0.1 rad/s
    # TODO(SD5.3): 2. S2: pure x, pure y, pure yaw steps back to back
    # TODO(SD5.3): 3. S4: short 0.05 m/s pulses for latency measurement
    raise NotImplementedError('SD5.3: profile_set')


def main(argv: list[str] | None = None) -> int:
    """
    Publish the chosen profile at 50 Hz and return 0 when finished.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 on success (VR-2 met / finished), 1 otherwise.

    """
    # TODO(SD5.3): 1. parse --target and --profile; load base.cmd_vel_topic from the bringup YAML
    # TODO(SD5.3): 2. print the ros2 bag record command the operator must start first
    # TODO(SD5.3): 3. publish segments at 50 Hz, always end with zero velocity (also on Ctrl-C)
    raise NotImplementedError('SD5.3: record_profiles main')
