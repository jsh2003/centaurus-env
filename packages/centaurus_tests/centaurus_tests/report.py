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

import csv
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

    def __init__(self, name: str, results_dir: Path, settings: dict[str, Any],
                 required_pass_rate: float = 0.8, required_trials: int = 10,
                 verdict_name: str = 'VR-2') -> None:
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
        required_pass_rate
            Pass rate the summary verdict requires (VR-2: 0.8; FR-1 / NFR-2 runs: 1.0).
        required_trials
            Trials the summary verdict requires (VR-2: 10; test_parallel: 5).
        verdict_name
            Name of the criterion in the summary line, e.g. 'VR-2' or 'FR-1'.

        """
        self.name = name
        self.results_dir = Path(results_dir)
        self.settings = dict(settings)
        self.rows: list[TrialRow] = []
        self.required_pass_rate = required_pass_rate
        self.required_trials = required_trials
        self.verdict_name = verdict_name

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
        row = TrialRow(index=len(self.rows) + 1, passed=bool(passed), values=dict(values))
        self.rows.append(row)
        return row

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
        if not self.rows:
            raise ValueError(f'{self.name}: no trial recorded')
        return sum(1 for row in self.rows if row.passed) / len(self.rows)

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
        return len(self.rows) >= min_trials and self.pass_rate() >= min_pass_rate

    def meets_criterion(self) -> bool:
        """
        Return True if the scenario's own criterion holds (required trials and pass rate).

        Returns
        -------
        bool
            meets_vr2 with the required values of this report.

        """
        return self.meets_vr2(self.required_pass_rate, self.required_trials)

    def write_csv(self) -> Path:
        """
        Write all rows to results_dir/name/<name>.csv and return the path.

        Columns: index, passed, then the union of all value keys in first-seen order.

        Returns
        -------
        Path
            Path of the written CSV file results_dir/name/<name>.csv.

        """
        folder = self.results_dir / self.name
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{self.name}.csv'
        columns = ['index', 'passed'] + self._value_columns()
        with path.open('w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=columns, restval='')
            writer.writeheader()
            for row in self.rows:
                writer.writerow({'index': row.index, 'passed': row.passed, **row.values})
        return path

    def write_markdown(self) -> Path:
        """
        Write results_dir/name/<name>.md: settings, trials, pass rate, VR-2 verdict.

        Returns
        -------
        Path
            Path of the written Markdown file.

        """
        folder = self.results_dir / self.name
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{self.name}.md'
        columns = self._value_columns()
        lines = [f'# {self.name}', '', '| Setting | Value |', '|---|---|']
        lines += [f'| {key} | {value} |' for key, value in self.settings.items()]
        lines += ['', '## Trials', '', '| ' + ' | '.join(['index', 'passed'] + columns) + ' |',
                  '|' + '---|' * (len(columns) + 2)]
        for row in self.rows:
            cells = [str(row.index), 'yes' if row.passed else 'no']
            cells += [_cell(row.values.get(column, '')) for column in columns]
            lines.append('| ' + ' | '.join(cells) + ' |')
        lines.append('')
        if self.rows:
            passed = sum(1 for row in self.rows if row.passed)
            rate = 100.0 * self.pass_rate()
            lines.append(f'Pass rate: {passed}/{len(self.rows)} ({rate:.0f} %) - '
                         f"{self.verdict_name} met: {'yes' if self.meets_criterion() else 'no'}")
        else:
            lines.append(f'Pass rate: no trial recorded - {self.verdict_name} met: no')
        path.write_text('\n'.join(lines) + '\n')
        return path

    def _value_columns(self) -> list[str]:
        """
        Return the union of all value keys in first-seen order.

        Returns
        -------
        list[str]
            Column names.

        """
        columns: list[str] = []
        for row in self.rows:
            columns += [key for key in row.values if key not in columns]
        return columns


def _cell(value: Any) -> str:
    """
    Format one Markdown table cell (floats with 4 significant digits, '|' escaped).

    Parameters
    ----------
    value
        Cell value.

    Returns
    -------
    str
        Text of the cell.

    """
    if isinstance(value, float):
        return f'{value:.4g}'
    return str(value).replace('|', '/')
