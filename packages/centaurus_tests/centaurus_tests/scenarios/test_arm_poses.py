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
Scenario test_arm_poses: move the arm between named poses repeatedly (SD5.2, FR-5, SR-3, VR-2).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
    `ros2 run centaurus_tests test_arm_poses --target sim --trials 10`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_arm_poses/test_arm_poses.csv and test_arm_poses.md via
    centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

import time

from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, start
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig

MOVE_S = 8.0  # duration of every move [s], the SR-3 minimum

CRITERION = ('transport and home reached, controller confirmed (FR-5), in_transport_posture '
             'after transport (SR-6)')


def run_scenario(config: ScenarioConfig) -> ScenarioReport:
    """
    Run all trials of test_arm_poses and return the filled report.

    Parameters
    ----------
    config
        Target, number of trials, results folder, per-trial timeout [s].

    Returns
    -------
        The ScenarioReport with one row per trial (CSV and Markdown already written).

    Raises
    ------
    TimeoutError
        If the system does not answer within config.timeout_s.

    """
    client = start(config.target)
    report = ScenarioReport('test_arm_poses', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'commit': git_commit(), 'duration_s': MOVE_S,
                             'criterion': CRITERION})
    try:
        accepted, short = client.move_arm_to('home', duration_s=5.0,
                                             timeout_s=config.timeout_s)
        short_refused = bool(accepted and short is not None and not short.success
                             and '8' in short.reason)
        why = short.reason if short else ''
        client.get_logger().info(f'5 s request refused: {short_refused} ({why})')
        ok, first = client.move_arm_two_steps('transport', MOVE_S, config.timeout_s)
        if not (ok and first and first.success):
            why = first.reason if first else 'rejected'
            client.get_logger().error(f'could not reach transport: {why}')
        for _ in range(config.trials):
            row = {'short_request_refused': short_refused}
            passed = True
            for pose in ('transport', 'home'):
                started = time.monotonic()
                accepted, result = client.move_arm_to(pose, duration_s=MOVE_S,
                                                      timeout_s=config.timeout_s)
                row[f'{pose}_s'] = round(time.monotonic() - started, 2)
                row[f'{pose}_ok'] = bool(accepted and result and result.success)
                row[f'{pose}_path_checked'] = bool(result and result.path_checked)
                if not row[f'{pose}_ok']:
                    row['reason'] = result.reason if result else 'goal rejected'
                    passed = False
                if pose == 'transport' and row['transport_ok']:
                    time.sleep(0.5)
                    latest = client.latest(client.arm_status)
                    row['in_transport'] = bool(latest and latest[1].in_transport_posture)
                    passed = passed and row['in_transport']
            report.add_trial(passed and short_refused, **row)
        client.move_arm_to('transport', duration_s=MOVE_S, timeout_s=config.timeout_s)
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
    config = parse_args(
        'move the arm between named poses repeatedly',
        default_trials=10, argv=argv)
    report = run_scenario(config)
    return 0 if report.meets_vr2() else 1
