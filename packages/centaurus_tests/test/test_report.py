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
L1 tests of centaurus_tests.report (SD5.6, VR-2, DR-1).

TDD: written before the implementation. Marked xfail(raises=NotImplementedError, strict=True):
today they fail with NotImplementedError (CI green); a wrong implementation fails with
AssertionError (CI red); a correct implementation XPASSes, which strict=True turns into a failure
until the owner removes the marker (red -> green -> refactor).

Called by: pytest (colcon test). Calls: centaurus_tests.report.
Units and frames: column names carry the unit suffix (_m, _s, _deg).
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: verification (Rico) (module under test), reviewed by verification (Rico).
"""

import csv

from centaurus_tests.report import ScenarioReport
import pytest


def test_pass_rate_counts_passed_trials(tmp_path):
    """Compute the pass rate as passed / total (VR-2)."""
    report = ScenarioReport('test_task', tmp_path, {'target': 'sim'})
    for passed in (True, True, False, True):
        report.add_trial(passed, error_m=0.05)
    assert report.pass_rate() == pytest.approx(0.75)


def test_vr2_requires_ten_trials_and_80_percent(tmp_path):
    """Meet VR-2 only with >= 10 trials and >= 80 % pass rate; 8 of 10 is exactly enough."""
    report = ScenarioReport('test_task', tmp_path, {})
    for i in range(10):
        report.add_trial(i < 8)
    assert report.meets_vr2()
    short = ScenarioReport('short', tmp_path, {})
    for _ in range(9):
        short.add_trial(True)
    assert not short.meets_vr2()


def test_pass_rate_without_trials_raises(tmp_path):
    """
    Refuse to compute a pass rate without trials.

    Requirement: VR-2.
    """
    report = ScenarioReport('empty', tmp_path, {})
    with pytest.raises(ValueError):
        report.pass_rate()


def test_csv_contains_union_of_columns(tmp_path):
    """
    Write one CSV row per trial with the union of all value columns.

    Requirement: VR-2.
    """
    report = ScenarioReport('test_cancel', tmp_path, {})
    report.add_trial(True, stop_time_s=0.4)
    report.add_trial(False, stop_time_s=1.3, reason='late')
    path = report.write_csv()
    assert path.parent == tmp_path / 'test_cancel'
    with path.open() as handle:
        rows = list(csv.DictReader(handle))
    assert [r['stop_time_s'] for r in rows] == ['0.4', '1.3']
    assert rows[0]['reason'] == ''
    assert set(rows[0]) == {'index', 'passed', 'stop_time_s', 'reason'}


def test_markdown_reports_verdict(tmp_path):
    """Write a Markdown summary that states the pass rate and the VR-2 verdict."""
    report = ScenarioReport('test_task', tmp_path, {'target': 'sim'})
    for i in range(10):
        report.add_trial(i != 0)
    text = report.write_markdown().read_text()
    assert '# test_task' in text
    assert '9/10' in text
    assert 'VR-2 met: yes' in text


def test_markdown_names_the_scenario_criterion(tmp_path):
    """Write the scenario's own verdict (FR-1: 5 of 5) instead of VR-2 when it is configured."""
    report = ScenarioReport('test_parallel', tmp_path, {'target': 'sim'}, required_pass_rate=1.0,
                            required_trials=5, verdict_name='FR-1')
    for _ in range(5):
        report.add_trial(True)
    text = report.write_markdown().read_text()
    assert 'FR-1 met: yes' in text and report.meets_criterion() and not report.meets_vr2()
