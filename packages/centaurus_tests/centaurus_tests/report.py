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
CSV + Markdown result writer for scenario and sysid scripts (SD5.6, VR-2, DR-1).

Owner role: verification (Rico).

What it does:
    Collects one row per trial, writes results/<scenario>/<timestamp>.csv and a Markdown summary
    (pass rate, criteria, settings) in the style of the existing results/test3/ reports.

Called by:
    centaurus_tests/scenarios/*.py, centaurus_tests/sysid/*.py.
Calls:
    Python standard library only (csv, pathlib).

Units: whatever the caller puts in a row; column names carry the unit suffix (_m, _deg, _s).

Deliberately NOT done here:
    No ROS, no plotting, no judgement of what a trial is — the scenario decides pass/fail per row.
"""

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class TrialRow:
    """
    One trial of a scenario.

    Attributes
    ----------
    index
        Trial number starting at 1.
    passed
        Verdict of the scenario for this trial.
    values
        Measured values, e.g. {'error_m': 0.04, 'duration_s': 61.2}.

    """

    index: int
    passed: bool
    values: dict[str, Any] = field(default_factory=dict)


class ScenarioReport:
    """Accumulate trials and write CSV + Markdown files."""

    def __init__(self, name: str, results_dir: Path, settings: dict[str, Any]) -> None:
        """
        Prepare a report.

        Parameters
        ----------
        name
            Scenario name, e.g. 'test_task'; used as sub-folder of results_dir.
        results_dir
            Root results folder, e.g. Path('results').
        settings
            Settings to print in the summary (target, trials, git commit, ...).

        """
        self.name = name
        self.results_dir = Path(results_dir)
        self.settings = dict(settings)
        self.rows: list[TrialRow] = []

    def add_trial(self, passed: bool, **values: Any) -> TrialRow:
        """
        Append one trial and return the created row.

        Parameters
        ----------
        passed
            Verdict of this trial.
        **values
            Measured values (column name -> value).

        Returns
        -------
            The new TrialRow with index = number of trials so far.

        """
        # TODO(SD5.6): 1. create TrialRow(index=len(self.rows) + 1, passed=passed, values=values)
        # TODO(SD5.6): 2. append to self.rows and return it
        raise NotImplementedError('SD5.6: ScenarioReport.add_trial')

    def pass_rate(self) -> float:
        """
        Return passed / total in 0.0 .. 1.0.

        Returns
        -------
        float
            Passed trials / all trials in 0.0 .. 1.0.

        Raises
        ------
        ValueError
            If no trial was recorded.

        """
        # TODO(SD5.6): 1. raise ValueError if self.rows is empty
        # TODO(SD5.6): 2. return sum(row.passed) / len(self.rows)
        raise NotImplementedError('SD5.6: ScenarioReport.pass_rate')

    def meets_vr2(self, min_pass_rate: float = 0.8, min_trials: int = 10) -> bool:
        """
        Return True if >= min_trials trials ran and the pass rate is >= min_pass_rate (VR-2).

        Parameters
        ----------
        min_pass_rate
            Required pass rate in 0.0 .. 1.0 (VR-2: 0.8).
        min_trials
            Required number of trials (VR-2: 10).

        Returns
        -------
        bool
            True if VR-2 is met.

        """
        # TODO(SD5.6): 1. return len(self.rows) >= min_trials and self.pass_rate() >= min_pass_rate
        raise NotImplementedError('SD5.6: ScenarioReport.meets_vr2')

    def write_csv(self) -> Path:
        """
        Write all rows to results_dir/name/<name>.csv and return the path.

        Columns: index, passed, then the union of all value keys in first-seen order.

        Returns
        -------
        Path
            Path of the written CSV file results_dir/name/<name>.csv.

        """
        # TODO(SD5.6): 1. mkdir results_dir/name (parents=True, exist_ok=True)
        # TODO(SD5.6): 2. collect column names in first-seen order
        # TODO(SD5.6): 3. write with csv.DictWriter, missing values as empty cells
        raise NotImplementedError('SD5.6: ScenarioReport.write_csv')

    def write_markdown(self) -> Path:
        """
        Write results_dir/name/<name>.md: settings, trials, pass rate, VR-2 verdict.

        Returns
        -------
        Path
            Path of the written Markdown file.

        """
        # TODO(SD5.6): 1. header '# <name>' + settings as a two-column table
        # TODO(SD5.6): 2. trial table with the same columns as the CSV
        # TODO(SD5.6): 3. line 'Pass rate: k/n (p %) - VR-2 met: yes/no'
        raise NotImplementedError('SD5.6: ScenarioReport.write_markdown')
