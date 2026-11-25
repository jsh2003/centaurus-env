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
Scenario test_soak: repeat tasks for 30 minutes without a crash (SD5.5, NFR-2).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
    `ros2 run centaurus_tests test_soak --target sim --trials 1`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_soak/test_soak.csv and test_soak.md via centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

import argparse
import subprocess
import time

from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, start
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig
from centaurus_tests.scenarios.test_task import run_trial, TARGETS as TASK_TARGETS

TARGETS = (TASK_TARGETS[0], TASK_TARGETS[4])  # the two targets the soak alternates between
NODES = ('arm_interface', 'base_interface', 'task_server')

CRITERION = ('NFR-2: repeated tasks for the whole time, no node crash (same PIDs), no task '
             'stuck beyond its timeout; memory growth of the three nodes logged')


def _pids() -> dict[str, list[int]]:
    """Return the PIDs of our three node processes (by executable name)."""
    found = {}
    for node in NODES:
        done = subprocess.run(['pgrep', '-f', f'lib/centaurus_[a-z]*/{node}'],
                              capture_output=True, text=True)
        found[node] = sorted(int(p) for p in done.stdout.split())
    return found


def _memory_mb(pids: dict[str, list[int]]) -> tuple[float, ...]:
    """Return the resident memory [MB] of each node (first PID), NaN if gone."""
    values = []
    for node in NODES:
        try:
            with open(f'/proc/{pids[node][0]}/status') as handle:
                rss = next(line for line in handle if line.startswith('VmRSS'))
            values.append(round(int(rss.split()[1]) / 1024.0, 1))
        except (IndexError, OSError, StopIteration):
            values.append(float('nan'))
    return tuple(values)


def run_scenario(config: ScenarioConfig, minutes: float = 30.0) -> ScenarioReport:
    """
    Run all trials of test_soak and return the filled report.

    Parameters
    ----------
    config
        Target, number of trials, results folder, per-trial timeout [s].
    minutes
        Soak duration [min] (NFR-2: 30).

    Returns
    -------
        The ScenarioReport with one row per trial (CSV and Markdown already written).

    Raises
    ------
    TimeoutError
        If the system does not answer within config.timeout_s.

    """
    client = start(config.target)
    report = ScenarioReport('test_soak', config.results_dir,
                            {'target': config.target, 'minutes': minutes, 'commit': git_commit(),
                             'targets (task frame)': str(TARGETS),
                             'criterion': CRITERION},
                            required_pass_rate=1.0, required_trials=1, verdict_name='NFR-2')
    samples = []
    try:
        reason = client.return_to(client.base_pose())
        if reason:
            raise RuntimeError(f'cannot prepare the robot: {reason}')
        start_pose = client.base_pose()
        pids = _pids()
        began = time.monotonic()
        next_sample = began
        index = 0
        while time.monotonic() - began < minutes * 60.0:
            if time.monotonic() >= next_sample:
                samples.append((round((time.monotonic() - began) / 60.0, 1), _memory_mb(pids)))
                next_sample += 60.0
            position, axis = TARGETS[index % len(TARGETS)]
            index += 1
            started = time.monotonic()
            try:
                row, passed = run_trial(client, config, position, axis)
            except TimeoutError as error:
                row, passed = {'reason': f'stuck: {error}'}, False
            row['t_min'] = round((started - began) / 60.0, 2)
            alive = _pids()
            row['nodes_alive'] = alive == pids
            row['task_passed'] = passed
            stuck = str(row.get('reason', '')).startswith('stuck')
            report.add_trial(row['nodes_alive'] and not stuck, **row)  # NFR-2: crash / stuck
            client.get_logger().info(f'task {index}: passed={passed} alive={row["nodes_alive"]}')
            if not row['nodes_alive']:
                break
            back = client.return_to(start_pose)
            if back:
                report.add_trial(False, reason=f'return to start failed: {back}',
                                 t_min=round((time.monotonic() - began) / 60.0, 2))
                break
        samples.append((round((time.monotonic() - began) / 60.0, 1), _memory_mb(pids)))
        report.settings['elapsed_min'] = round((time.monotonic() - began) / 60.0, 1)
        report.settings['memory_mb (t_min: arm, base, task)'] = str(samples)
    finally:
        report.write_csv()
        report.write_markdown()
        client.close()
    return report


def main(argv: list[str] | None = None) -> int:
    """
    Parse arguments, run the scenario and return 0 if VR-2 is met, else 1.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        Exit code: 0 on success (VR-2 met / finished), 1 otherwise.

    """
    extra = argparse.ArgumentParser(add_help=False)
    extra.add_argument('--minutes', type=float, default=30.0)
    known, rest = extra.parse_known_args(argv)
    config = parse_args(
        'repeat tasks for 30 minutes without a crash',
        default_trials=1, argv=rest)
    report = run_scenario(config, known.minutes)
    # NFR-2: no crash and no failure over the whole time
    return 0 if report.rows and report.meets_vr2(min_pass_rate=1.0, min_trials=1) else 1
