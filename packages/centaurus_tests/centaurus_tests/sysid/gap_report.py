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

from centaurus_tests.sysid.analyse_steps import StepModel


def compare_models(sim: StepModel, real: StepModel) -> dict[str, float]:
    """Return relative differences {'gain_rel', 'tau_rel', 'dead_time_abs_s'} real vs sim."""
    # TODO(SD5.3): 1. gain_rel = (real.gain - sim.gain) / sim.gain
    # TODO(SD5.3): 2. tau_rel likewise; dead_time_abs_s = real - sim
    raise NotImplementedError('SD5.3: compare_models')


def drift_per_metre(odom_distance_m: float, external_distance_m: float) -> float:
    """
    Return |odom - external| / external [m/m] for the S3 drift test.

    Raises
    ------
    ValueError
        If external_distance_m <= 0.

    """
    # TODO(SD5.3): 1. refuse non-positive external distance
    # TODO(SD5.3): 2. return the absolute difference divided by the external distance
    raise NotImplementedError('SD5.3: drift_per_metre')


def main(argv: list[str] | None = None) -> int:
    """Write results/sysid/gap_report.md and return 0."""
    # TODO(SD5.3): 1. load both CSVs, fit with analyse_steps.fit_step
    # TODO(SD5.3): 2. compare per axis, add drift rows, write via ScenarioReport-like Markdown
    raise NotImplementedError('SD5.3: gap_report main')
