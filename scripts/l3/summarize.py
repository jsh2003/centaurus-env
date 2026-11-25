#!/usr/bin/env python3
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
L3 summary: one Markdown report and one verdict for a run of scripts/l3/run_l3.sh (VR-1, VR-2, NFR-2).

Owner role: verification (Rico), Digital Twin (Lartey).

Reads from the run folder:
    meta.env            KEY=value lines written by run_l3.sh (sha, ref, date, durations, cleanup, ready)
    scenarios.tsv       name, start wall [s], end wall [s], exit code (one line per scenario run)
    rtf.csv             wall_s,sim_s samples of /clock (l3_monitor.py rtf)
    results/<scenario>/<scenario>.csv   written by centaurus_tests.report.ScenarioReport
Writes:
    <run folder>/<prefix>_<PASS|FAIL>.md (prefix L3_<date>_<time>_<sha>) and prints the verdict as the
    last line.

Verdict rules:
    test_task, test_soak: the exit code of the scenario script (its own VR-2 / NFR-2 verdict).
    test_cancel: the exit code, UNLESS the median real-time factor during the scenario is below
    RTF_MIN. Then the wall-clock part of FR-8 (both robots still within 1 s) cannot be judged from
    this run: it is reported as "not assessable" and the scenario is judged on its functional part
    only (cancel reached STOP, result not successful, reset required, new goal refused before reset,
    reset back to IDLE) with the same 8 of 10 rule (VR-2).
    Overall PASS only if the sim became ready, every scenario passed and cleanup left nothing behind.
"""

import argparse
import csv
import statistics
import sys
from pathlib import Path

RTF_MIN = 0.8              # decided 25 Nov 2026 (Lartey): below this FR-8 timing is not assessable
VR2_RATE, VR2_TRIALS = 0.8, 10
CANCEL_FUNCTIONAL = ('moving_before', 'state_after', 'reset_required',
                     'new_goal_refused_before_reset', 'reset_ok', 'state_after_reset')


def read_meta(run: Path) -> dict:
    """Return the KEY=value pairs of meta.env."""
    meta = {}
    path = run / 'meta.env'
    if path.exists():
        for line in path.read_text(encoding='utf-8').splitlines():
            if '=' in line:
                key, value = line.split('=', 1)
                meta[key.strip()] = value.strip()
    return meta


def read_scenarios(run: Path) -> list[dict]:
    """Return one dict per scenario run: name, start, end, code."""
    rows = []
    path = run / 'scenarios.tsv'
    if path.exists():
        for line in path.read_text(encoding='utf-8').splitlines():
            parts = line.split('\t')
            if len(parts) == 4:
                rows.append({'name': parts[0], 'start': float(parts[1]), 'end': float(parts[2]),
                             'code': int(parts[3])})
    return rows


def read_rtf(run: Path) -> list[tuple[float, float]]:
    """Return the (wall_s, sim_s) samples."""
    path = run / 'rtf.csv'
    if not path.exists():
        return []
    with path.open(encoding='utf-8') as handle:
        return [(float(r['wall_s']), float(r['sim_s'])) for r in csv.DictReader(handle)]


def rtf_between(samples: list[tuple[float, float]], start: float, end: float) -> float | None:
    """Return the median real-time factor of consecutive samples inside [start, end], or None."""
    inside = [s for s in samples if start <= s[0] <= end]
    ratios = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(inside, inside[1:]) if b[0] > a[0]]
    return statistics.median(ratios) if ratios else None


def read_trials(run: Path, name: str) -> list[dict]:
    """Return the CSV rows of one scenario (empty if it wrote none)."""
    path = run / 'results' / name / f'{name}.csv'
    if not path.exists():
        return []
    with path.open(encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def _true(value: str) -> bool:
    return str(value).strip().lower() == 'true'


def cancel_functional(row: dict) -> bool:
    """Return True if a test_cancel trial passed its functional (time-independent) part."""
    return (_true(row.get('moving_before', '')) and not _true(row.get('result_success', 'True'))
            and row.get('state_after') == 'STOP' and _true(row.get('reset_required', ''))
            and _true(row.get('new_goal_refused_before_reset', ''))
            and _true(row.get('reset_ok', '')) and row.get('state_after_reset') == 'IDLE')


def judge(run: Path) -> tuple[str, list[str]]:
    """Return (verdict, markdown lines) for the run folder."""
    meta = read_meta(run)
    scenarios = read_scenarios(run)
    samples = read_rtf(run)
    lines, verdicts = [], []
    ready = meta.get('ready') == 'yes'
    cleanup = meta.get('cleanup') == 'clean'
    whole = rtf_between(samples, float('-inf'), float('inf'))

    table = ['| Scenario | Exit code | Duration [min] | RTF (median) | Verdict | Note |',
             '|---|---|---|---|---|---|']
    details = []
    for sc in scenarios:
        rtf = rtf_between(samples, sc['start'], sc['end'])
        rtf_text = f'{rtf:.2f}' if rtf is not None else 'n/a'
        minutes = (sc['end'] - sc['start']) / 60.0
        trials = read_trials(run, sc['name'])
        note = ''
        verdict = 'PASS' if sc['code'] == 0 else 'FAIL'
        if sc['code'] == 124:
            note = 'scenario timed out (wall clock)'
        elif sc['name'] in ('test_task', 'test_cancel') and 0 < len(trials) < VR2_TRIALS:
            note = f'only {len(trials)} trials: VR-2 needs at least {VR2_TRIALS}'
        if sc['name'] == 'test_cancel' and (rtf is None or rtf < RTF_MIN) and sc['code'] != 124:
            passed = sum(cancel_functional(r) for r in trials)
            ok = len(trials) >= VR2_TRIALS and passed / max(len(trials), 1) >= VR2_RATE
            verdict = 'PASS' if ok else 'FAIL'
            note = (f'FR-8 timing (stop within 1 s): **not assessable** (RTF {rtf_text} < {RTF_MIN});'
                    f' judged on the functional part only: {passed}/{len(trials)}')
        verdicts.append(verdict)
        table.append(f"| {sc['name']} | {sc['code']} | {minutes:.1f} | {rtf_text} | **{verdict}** |"
                     f' {note} |')
        details.extend(_details(sc['name'], trials))

    overall = 'PASS' if (ready and cleanup and scenarios and all(v == 'PASS' for v in verdicts)) \
        else 'FAIL'
    lines += [f"# L3 Digital Twin run — {overall}", '',
              '| Item | Value |', '|---|---|',
              f"| Commit | `{meta.get('sha', '?')}` (ref `{meta.get('ref', '?')}`) |",
              f"| Started (Europe/Paris) | {meta.get('date', '?')} |",
              f"| Duration | {meta.get('duration_min', '?')} min (build {meta.get('build_min', '?')},"
              f" sim ready after {meta.get('ready_min', '?')} min) |",
              f"| Host | {meta.get('host', '?')}, ROS_DOMAIN_ID {meta.get('domain', '?')},"
              f" GZ_PARTITION {meta.get('gz_partition', '?')} |",
              f"| Real-time factor, whole run (median) | {whole:.2f} |" if whole is not None
              else '| Real-time factor | no /clock samples |',
              f"| Sim ready | {'yes' if ready else 'NO'} |",
              f"| Interrupted | {'**yes** (Ctrl+C or cancelled job)' if meta.get('interrupted') == 'yes' else 'no'} |",
              f"| Cleanup | {meta.get('cleanup', '?')} |",
              '', '## Scenarios', ''] + table + ['']
    if not ready:
        lines += ['The simulation did not become ready; see logs/sim.log and logs/ready.log.', '']
    lines += details
    lines += ['## Rules', '',
              '- test_task / test_soak: verdict of the scenario script (VR-2 >= 8/10 inside 10 cm and 5 deg'
              ' against the Gazebo pose; NFR-2: 30 min, no crash, no stuck task).',
              f'- test_cancel: FR-8 "both robots stop within 1 s" is a wall-clock requirement. With a'
              f' real-time factor below {RTF_MIN} it is reported as not assessable and the trial is judged'
              ' on its functional part (STOP, reset required, new goal refused, reset to IDLE).',
              '- Overall PASS needs: sim ready, every scenario PASS, no process left after cleanup.', '']
    return overall, lines


def _details(name: str, trials: list[dict]) -> list[str]:
    if not trials:
        return [f'### {name}', '', 'No trial rows written.', '']
    if name == 'test_task':
        out = [f'### {name}: Gazebo truth vs the estimate of the code', '',
               '| Trial | Passed | Error Gazebo [m] | Error estimated by the code [m] | Tool axis Gazebo [deg]'
               ' | Tool axis estimated [deg] | Duration [s] | Reason |',
               '|---|---|---|---|---|---|---|---|']
        for r in trials:
            out.append(f"| {r.get('index')} | {r.get('passed')} | {r.get('error_m', '')} |"
                       f" {r.get('estimate_error_m', '')} | {r.get('axis_angle_deg', '')} |"
                       f" {r.get('estimate_axis_deg', '')} | {r.get('duration_s', '')} |"
                       f" {r.get('reason', '')} |")
        return out + ['']
    if name == 'test_cancel':
        out = [f'### {name}', '', '| Trial | Passed (script) | Functional part | Cancel in | Stop after [s]'
               ' | Base / tip speed after 1 s [m/s] | Reason |', '|---|---|---|---|---|---|---|']
        for r in trials:
            out.append(f"| {r.get('index')} | {r.get('passed')} | {cancel_functional(r)} |"
                       f" {r.get('cancel_in', '')} | {r.get('status_stop_s', '')} |"
                       f" {r.get('base_speed_after_1s_mps', '')} / {r.get('tip_speed_after_1s_mps', '')} |"
                       f" {r.get('reason', '')} |")
        return out + ['']
    passed = sum(_true(r.get('passed', '')) for r in trials)
    return [f'### {name}', '', f'{passed} of {len(trials)} rows passed; full table in the CSV.', '']


def main(argv=None) -> int:
    """Write the Markdown report; print the verdict last; exit 0 for PASS, 1 for FAIL."""
    parser = argparse.ArgumentParser(description='Summarise one L3 run folder.')
    parser.add_argument('run', type=Path)
    parser.add_argument('--prefix', required=True,
                        help='report name before the verdict, e.g. L3_2026-11-26_0100_46cc950')
    args = parser.parse_args(argv)
    verdict, lines = judge(args.run)
    (args.run / f'{args.prefix}_{verdict}.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(verdict)
    return 0 if verdict == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
