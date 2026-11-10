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
Scenario test_cancel: cancel a running task and measure the stop time (SD5.5, FR-8, SR-4, SR-5).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never run from CI.
    `ros2 run centaurus_tests test_cancel --target sim --trials 10`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_cancel/test_cancel.csv and test_cancel.md via
    centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig


def run_scenario(config: ScenarioConfig) -> ScenarioReport:
    """
    Run all trials of test_cancel and return the filled report.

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
    # TODO(SD5.5): 1. start ExecuteTask, wait until state is BASE_MOVE (then repeat once in
    #                 ARM_REACH)
    # TODO(SD5.5): 2. send cancel, record t_cancel; watch /centaurus/base/status and
    #                 /centaurus/arm/status
    # TODO(SD5.5): 3. stop time = first status with moving false on both minus t_cancel; pass if <=
    #                 1 s
    # TODO(SD5.5): 4. check that a new goal is refused while reset_required is true, then call
    #                 /centaurus/reset (SR-4)
    # TODO(SD5.5): 5. write the report
    raise NotImplementedError('SD5.5: scenario test_cancel')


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
        'cancel a running task and measure the stop time',
        default_trials=10, argv=argv)
    report = run_scenario(config)
    return 0 if report.meets_vr2() else 1
