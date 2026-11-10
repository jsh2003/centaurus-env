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
Shared command-line options for all scenario scripts (SD5.6, VR-1, VR-2).

Called by: every centaurus_tests/scenarios/test_*.py main().
Calls: argparse only.

Deliberately NOT done here: no ROS calls. Scenario scripts are run by a human against a running
system (`target:=sim` first, then `target:=real`, VR-1); they are NOT collected by colcon test.

Owner role: verification (Rico).
Units and frames: timeouts [s].
"""

import argparse
from dataclasses import dataclass
from pathlib import Path


@dataclass
class ScenarioConfig:
    """
    Settings of one scenario run.

    Attributes
    ----------
    target
        'sim' or 'real' — must match the running centaurus.launch.py target.
    trials
        Number of repetitions (VR-2: >= 10).
    results_dir
        Output root; files go to results_dir/<scenario>/.
    timeout_s
        Per-trial timeout [s].

    """

    target: str
    trials: int
    results_dir: Path
    timeout_s: float


def parse_args(description: str, default_trials: int = 10,
               argv: list[str] | None = None) -> ScenarioConfig:
    """
    Parse the common options and return a ScenarioConfig.

    Parameters
    ----------
    description
        Help text of the scenario.
    default_trials
        Default number of trials (VR-2: >= 10).
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    ScenarioConfig
        The parsed ScenarioConfig.

    """
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--target', choices=['sim', 'real'], default='sim')
    parser.add_argument('--trials', type=int, default=default_trials)
    parser.add_argument('--results-dir', type=Path, default=Path('results'))
    parser.add_argument('--timeout', type=float, default=300.0)
    ns = parser.parse_args(argv)
    return ScenarioConfig(ns.target, ns.trials, ns.results_dir, ns.timeout)
