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
Sysid: fit per-axis first-order-plus-dead-time models from recorded step responses (SD5.3).

Owner role: base motion layer (SD5.3).

What it does:
    Reads a bag/CSV export of cmd_vel and platform/odom(/filtered) for S1/S2 and fits y(t) = K * (1
    - exp(-(t - T_d) / tau)) per axis. The gains K_p, K_theta in common.yaml are set from these
    models (decision record SD5.3).

Called by: a human after record_profiles.py; `ros2 run centaurus_tests analyse_steps <csv>`.
Calls: numpy (no ROS).

Units: s, m/s, rad/s.

Deliberately NOT done here: no controller tuning automation, no plots (optional later).
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class StepModel:
    """
    First-order-plus-dead-time model of one axis.

    Attributes
    ----------
    gain
        Steady-state gain K [-] (measured / commanded velocity).
    time_constant_s
        tau [s].
    dead_time_s
        T_d [s].

    """

    gain: float
    time_constant_s: float
    dead_time_s: float


def fit_step(t_s: list[float], command: list[float], response: list[float]) -> StepModel:
    """
    Fit a StepModel to one step.

    Parameters
    ----------
    t_s
        Sample times [s], increasing.
    command
        Commanded velocity per sample [m/s or rad/s].
    response
        Measured velocity per sample (odometry twist) [m/s or rad/s].

    Returns
    -------
        The fitted StepModel.

    Raises
    ------
    ValueError
        Lists of different length or no step found in command.

    """
    # TODO(SD5.3): 1. find the step time (first sample where |command| > 0)
    # TODO(SD5.3): 2. gain = mean(response over the last 30 % of the step) / step amplitude
    # TODO(SD5.3): 3. dead time = first time response exceeds 5 % of the final value
    # TODO(SD5.3): 4. tau = time from dead time to 63 % of the final value
    raise NotImplementedError('SD5.3: fit_step')


def main(argv: list[str] | None = None) -> int:
    """
    Fit all steps in a CSV export and print a Markdown table; return 0 on success.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 on success (VR-2 met / finished), 1 otherwise.

    """
    # TODO(SD5.3): 1. parse the CSV path (Path) and the axis column names
    # TODO(SD5.3): 2. split into steps, call fit_step, print one table row per step
    raise NotImplementedError('SD5.3: analyse_steps main')
