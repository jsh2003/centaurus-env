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

import argparse
import csv
from dataclasses import dataclass
import math
from pathlib import Path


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
    if not len(t_s) == len(command) == len(response):
        raise ValueError(f'lengths differ: {len(t_s)} times, {len(command)} commands, '
                         f'{len(response)} responses')
    start = next((i for i, c in enumerate(command) if abs(c) > 0.0), None)
    if start is None:
        raise ValueError('no step found in the command')
    amplitude = command[start]
    end = next((i for i in range(start, len(command)) if command[i] != amplitude), len(command))
    times = [t - t_s[start] for t in t_s[start:end]]
    values = [r for r in response[start:end] if math.isfinite(r)]
    if len(values) < 3 or len(values) != len(times):
        pairs = [(t, r) for t, r in zip(times, response[start:end]) if math.isfinite(r)]
        if len(pairs) < 3:
            raise ValueError('not enough response samples during the step')
        times, values = [p[0] for p in pairs], [p[1] for p in pairs]
    tail = values[int(len(values) * 0.7):]
    final = sum(tail) / len(tail)
    gain = final / amplitude
    # Crossing times of 5 % and 63 % of the final value, linearly interpolated between samples.
    # For y = K (1 - exp(-(t - T_d) / tau)) they lie at T_d + 0.0513 tau and T_d + tau, so both
    # parameters follow without the bias of taking the 5 % crossing as the dead time.
    t05, t63 = (_crossing(times, values, level * final) for level in (0.05, 0.63))
    tau = (t63 - t05) / (1.0 - FIVE_PERCENT_DELAY)
    return StepModel(gain=gain, time_constant_s=tau, dead_time_s=t05 - FIVE_PERCENT_DELAY * tau)


AXES = (('x', 'vx'), ('y', 'vy'), ('yaw', 'wz'))
FIVE_PERCENT_DELAY = -math.log(0.95)  # 5 % of a first-order step is reached after 0.0513 tau


def _crossing(times: list[float], values: list[float], level: float) -> float:
    """
    Return the first time |value| reaches |level| (linear interpolation), NaN if never.

    Parameters
    ----------
    times
        Sample times [s].
    values
        Samples.
    level
        Threshold (sign ignored).

    Returns
    -------
    float
        Crossing time [s].

    """
    for k in range(1, len(values)):
        if abs(values[k]) >= abs(level):
            a, b = abs(values[k - 1]), abs(values[k])
            frac = (abs(level) - a) / (b - a) if b > a else 0.0
            return times[k - 1] + frac * (times[k] - times[k - 1])
    return math.nan


def read_csv(path: Path) -> list[dict[str, float]]:
    """
    Read a record_profiles CSV into rows of floats.

    Parameters
    ----------
    path
        CSV file.

    Returns
    -------
    list[dict[str, float]]
        One dict per sample.

    """
    with Path(path).open() as handle:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(handle)]


def fit_all(rows: list[dict[str, float]], source: str = 'odom'):
    """
    Fit every step of every axis in a recording.

    Parameters
    ----------
    rows
        Samples from read_csv.
    source
        'odom' (raw wheel odometry) or 'filt' (EKF).

    Returns
    -------
    list[tuple[str, float, StepModel]]
        (axis, amplitude, model) per step, in time order.

    """
    fits = []
    for axis, field in AXES:
        command = [row[f'cmd_{field}'] for row in rows]
        response = [row[f'{source}_{field}'] for row in rows]
        t_s = [row['t_s'] for row in rows]
        i = 0
        while i < len(command):
            if command[i] != 0.0:
                j = i
                while j < len(command) and command[j] == command[i]:
                    j += 1
                window = slice(max(0, i - 1), j)
                fits.append((axis, command[i], fit_step(t_s[window], command[window],
                                                        response[window])))
                i = j
            else:
                i += 1
    fits.sort(key=lambda fit: fit[0])
    return fits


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
    parser = argparse.ArgumentParser(description='fit first-order-plus-dead-time models')
    parser.add_argument('csv', type=Path, help='CSV written by record_profiles')
    parser.add_argument('--source', choices=['odom', 'filt'], default='odom',
                        help='measured velocity: raw wheel odometry or the EKF')
    args = parser.parse_args(argv)
    rows = read_csv(args.csv)
    print(f'| axis | step | gain | tau [s] | dead time [s] |  ({args.csv.name}, {args.source})')
    print('|---|---|---|---|---|')
    for axis, amplitude, model in fit_all(rows, args.source):
        print(f'| {axis} | {amplitude:+.3f} | {model.gain:.3f} | {model.time_constant_s:.3f} | '
              f'{model.dead_time_s:.3f} |')
    return 0
