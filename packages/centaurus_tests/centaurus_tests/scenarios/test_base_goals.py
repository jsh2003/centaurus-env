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
Scenario test_base_goals: base goals within 10 cm / 5 deg (SD5.3, FR-4, SR-3, VR-2).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
    `ros2 run centaurus_tests test_base_goals --target sim --trials 10`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_base_goals/test_base_goals.csv and test_base_goals.md via
    centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

import math
import time

from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, start
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig
import numpy as np

# Goals relative to the start pose (forward, left [m], heading change [rad]); the last returns.
GOALS = ((0.5, 0.0, 0.0), (0.5, 0.3, 0.3), (0.0, 0.0, 0.0))

CRITERION = ('every goal succeeded with the measured stop pose within 10 cm / 5 deg (FR-4 '
             'internal stop criterion); in the sim also checked against the Gazebo pose')


def run_scenario(config: ScenarioConfig) -> ScenarioReport:
    """
    Run all trials of test_base_goals and return the filled report.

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
    report = ScenarioReport('test_base_goals', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'commit': git_commit(), 'goals': str(GOALS),
                             'criterion': CRITERION})
    try:
        accepted, result = client.move_arm_two_steps('transport', 8.0, config.timeout_s)
        if not (accepted and result and result.success):
            raise RuntimeError(f"arm not in transport: {result.reason if result else 'rejected'}")
        time.sleep(0.5)
        frame_id, x0, y0, yaw0 = client.base_pose()
        truth_start = client.truth()['base_link'] if config.target == 'sim' else None
        for _ in range(config.trials):
            row, passed = {}, True
            for k, (dx, dy, dyaw) in enumerate(GOALS, start=1):
                gx = x0 + math.cos(yaw0) * dx - math.sin(yaw0) * dy
                gy = y0 + math.sin(yaw0) * dx + math.cos(yaw0) * dy
                started = time.monotonic()
                accepted, result = client.drive_base(frame_id, gx, gy, yaw0 + dyaw,
                                                     config.timeout_s)
                ok = bool(accepted and result and result.success)
                row[f'g{k}_s'] = round(time.monotonic() - started, 1)
                row[f'g{k}_error_m'] = result.error_m if result else math.nan
                row[f'g{k}_error_deg'] = result.error_deg if result else math.nan
                if truth_start is not None:  # sim: error of the real stop pose (Gazebo, O-4)
                    goal_world = truth_start @ np.array([dx, dy, 0.0, 1.0])
                    stop = client.truth()['base_link']
                    row[f'g{k}_truth_error_m'] = round(
                        float(np.hypot(*(stop[:2, 3] - goal_world[:2]))), 4)
                if not (ok and result.error_m <= 0.10 + 1e-9 and result.error_deg <= 5.0 + 1e-9):
                    passed = False
                    row['reason'] = result.reason if result else 'goal rejected'
            report.add_trial(passed, **row)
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
        'drive the base to a list of goals and check 10 cm / 5 deg',
        default_trials=10, argv=argv)
    report = run_scenario(config)
    return 0 if report.meets_vr2() else 1
