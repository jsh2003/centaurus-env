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
Sysid: compare sim and real models and write the sim-to-real gap report (SD5.3 decision record).

Owner role: base motion layer (SD5.3), reviewed by verification (Rico).

What it does:
    Takes the StepModels of the same profile in sim and on R100-0135 and the S3 drift measurement,
    and writes results/sysid/gap_report.md: per-axis gain/tau/dead-time differences and odometry
    drift per metre. Input for the decision whether PoseSource needs a correction (CLAUDE.md §6).

Called by: a human; `ros2 run centaurus_tests gap_report sim.csv real.csv`.
Calls: centaurus_tests.sysid.analyse_steps, centaurus_tests.report.

Units: s, m, m/s, rad/s; drift in m per m driven.

Deliberately NOT done here: no decision — the report shows numbers, the team decides.
"""

import argparse
import math
from pathlib import Path

from centaurus_tests.sysid.analyse_steps import fit_all, read_csv, StepModel


def compare_models(sim: StepModel, real: StepModel) -> dict[str, float]:
    """
    Return relative differences {'gain_rel', 'tau_rel', 'dead_time_abs_s'} real vs sim.

    Parameters
    ----------
    sim
        Model fitted from the Digital Twin recording.
    real
        Model fitted from the R100-0135 recording.

    Returns
    -------
    dict[str, float]
        Dict with gain_rel, tau_rel and dead_time_abs_s.

    """
    def relative(real_value: float, sim_value: float) -> float:
        return (real_value - sim_value) / sim_value if sim_value else math.nan

    return {'gain_rel': relative(real.gain, sim.gain),
            'tau_rel': relative(real.time_constant_s, sim.time_constant_s),
            'dead_time_abs_s': real.dead_time_s - sim.dead_time_s}


def drift_per_metre(odom_distance_m: float, external_distance_m: float) -> float:
    """
    Return |odom - external| / external [m/m] for the S3 drift test.

    Parameters
    ----------
    odom_distance_m
        Distance driven according to odometry [m].
    external_distance_m
        Distance measured externally (floor marks / tape) [m].

    Returns
    -------
    float
        Odometry drift [m per m driven].

    Raises
    ------
    ValueError
        If external_distance_m <= 0.

    """
    if not external_distance_m > 0.0:
        raise ValueError(f'external distance must be > 0, got {external_distance_m}')
    return abs(odom_distance_m - external_distance_m) / external_distance_m


def main(argv: list[str] | None = None) -> int:
    """
    Write results/sysid/gap_report.md and return 0.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 on success (VR-2 met / finished), 1 otherwise.

    """
    parser = argparse.ArgumentParser(description='compare sim and real step models (SD5.3)')
    parser.add_argument('sim_csv', type=Path)
    parser.add_argument('real_csv', type=Path)
    parser.add_argument('--source', choices=['odom', 'filt'], default='odom')
    parser.add_argument('--drift', type=float, nargs=2, metavar=('ODOM_M', 'EXTERNAL_M'),
                        action='append', default=[],
                        help='odometry vs external distance of one S3 drive (repeatable)')
    parser.add_argument('--output', type=Path, default=Path('results') / 'sysid' / 'gap_report.md')
    args = parser.parse_args(argv)
    sim = fit_all(read_csv(args.sim_csv), args.source)
    real = fit_all(read_csv(args.real_csv), args.source)
    lines = ['# Sim-to-real gap (SD5.3)', '', f'sim: {args.sim_csv} - real: {args.real_csv} - '
             f'source: {args.source}', '',
             '| axis | step | sim gain | real gain | gain rel | tau rel | dead time diff [s] |',
             '|---|---|---|---|---|---|---|']
    for (axis, amplitude, s_model), (_, _, r_model) in zip(sim, real):
        diff = compare_models(s_model, r_model)
        lines.append(f'| {axis} | {amplitude:+.3f} | {s_model.gain:.3f} | {r_model.gain:.3f} | '
                     f"{diff['gain_rel']:+.1%} | {diff['tau_rel']:+.1%} | "
                     f"{diff['dead_time_abs_s']:+.3f} |")
    if args.drift:
        lines += ['', '| S3 drive | odometry [m] | external [m] | drift per metre |',
                  '|---|---|---|---|']
        for k, (odom, external) in enumerate(args.drift, start=1):
            lines.append(f'| {k} | {odom:.3f} | {external:.3f} | '
                         f'{drift_per_metre(odom, external):.1%} |')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    return 0
