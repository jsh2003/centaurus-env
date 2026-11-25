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
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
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

import time

from centaurus_interfaces.action import ExecuteTask
from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, quaternion_for_axis, start
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig
import numpy as np

TARGET = ((1.30, 0.20, 0.60), (0.0, 0.0, -1.0))  # task frame [m], tool axis down
STOP_LIMIT_S = 1.0       # FR-8: both robots stop within 1 s
STILL_SPEED_MPS = 0.005  # Gazebo: base and flange slower than this = standing still

CRITERION = ('after cancel in BASE_MOVE (odd trials) / ARM_REACH (even): BaseStatus and '
             'ArmStatus not moving within 1 s, robot standing still (Gazebo, sim), STOP with'
             ' reset_required, a new goal refused until /centaurus/reset (FR-8, SR-4)')


def _goal(client) -> ExecuteTask.Goal:
    """Return the ExecuteTask goal of TARGET."""
    goal = ExecuteTask.Goal()
    goal.target.header.frame_id = client.cfg['centaurus.task_frame_id']
    p = goal.target.pose.position
    p.x, p.y, p.z = TARGET[0]
    o = goal.target.pose.orientation
    o.x, o.y, o.z, o.w = quaternion_for_axis(TARGET[1])
    return goal


def _speeds(client, window_s: float = 0.2) -> tuple[float, float]:
    """Return (base speed, flange speed) [m/s] from two Gazebo samples window_s apart."""
    first = client.truth()
    time.sleep(window_s)
    second = client.truth()
    base = float(np.linalg.norm(second['base_link'][:3, 3] - first['base_link'][:3, 3]))
    tip = float(np.linalg.norm(second['tip'][:3, 3] - first['tip'][:3, 3]))
    return base / window_s, tip / window_s


def cancel_trial(client, config: ScenarioConfig, state: str):
    """
    Start a task, cancel it once `state` is reached and evaluate the stop.

    Parameters
    ----------
    client
        ScenarioClient.
    config
        Scenario settings.
    state
        'BASE_MOVE' or 'ARM_REACH'.

    Returns
    -------
    tuple
        (row: dict, passed: bool).

    """
    row = {'cancel_in': state}
    handle = client.send(client.execute, _goal(client))
    if not handle.accepted:
        row['reason'] = 'goal rejected'
        return row, False
    reached = client.wait_until(
        lambda: (latest := client.latest(client.task_status)) is not None
        and latest[1].state == state, config.timeout_s)
    if not reached:
        row['reason'] = f'state {state} not reached'
        return row, False
    time.sleep(1.5)  # let the motion get going
    moving_before = (client.latest(client.base_status)[1].moving if state == 'BASE_MOVE'
                     else client.latest(client.arm_status)[1].moving)
    t_cancel = time.monotonic()
    client.wait(handle.cancel_goal_async(), 5.0)

    def stopped_after(store):
        with client.lock:
            return next((t for t, m in store if t >= t_cancel and not m.moving), None)
    client.wait_until(lambda: stopped_after(client.base_status) is not None
                      and stopped_after(client.arm_status) is not None, 3.0)
    base_t, arm_t = stopped_after(client.base_status), stopped_after(client.arm_status)
    stop_s = max((base_t or 1e9) - t_cancel, (arm_t or 1e9) - t_cancel)
    row.update({'moving_before': moving_before, 'status_stop_s': round(stop_s, 3)})
    passed = bool(moving_before) and stop_s <= STOP_LIMIT_S
    if config.target == 'sim':
        time.sleep(max(0.0, t_cancel + STOP_LIMIT_S - time.monotonic()))
        base_speed, tip_speed = _speeds(client)
        row['base_speed_after_1s_mps'] = round(base_speed, 4)
        row['tip_speed_after_1s_mps'] = round(tip_speed, 4)
        passed = passed and base_speed < STILL_SPEED_MPS and tip_speed < STILL_SPEED_MPS
    result = client.result(handle, 10.0)
    row['result_success'] = result.success
    client.wait_until(lambda: client.latest(client.task_status)[1].state == 'STOP', 3.0)
    latest = client.latest(client.task_status)[1]
    row['state_after'] = latest.state
    row['reset_required'] = latest.reset_required
    second = client.send(client.execute, _goal(client))
    refused = not second.accepted
    if second.accepted:
        refused = not client.result(second, config.timeout_s).success
    row['new_goal_refused_before_reset'] = refused
    row['reset_ok'] = client.reset()
    client.wait_until(lambda: client.latest(client.task_status)[1].state == 'IDLE', 5.0)
    row['state_after_reset'] = client.latest(client.task_status)[1].state
    passed = (passed and not result.success and latest.state == 'STOP' and latest.reset_required
              and refused and row['reset_ok'] and row['state_after_reset'] == 'IDLE')
    return row, passed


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
    client = start(config.target)
    report = ScenarioReport('test_cancel', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'commit': git_commit(), 'target (task frame)': str(TARGET),
                             'criterion': CRITERION})
    try:
        reason = client.return_to(client.base_pose())
        if reason:
            raise RuntimeError(f'cannot prepare the robot: {reason}')
        start_pose = client.base_pose()
        for trial in range(config.trials):
            state = 'BASE_MOVE' if trial % 2 == 0 else 'ARM_REACH'
            row, passed = cancel_trial(client, config, state)
            report.add_trial(passed, **row)
            client.get_logger().info(f'trial {trial + 1}: passed={passed} {row}')
            reason = client.return_to(start_pose)
            if reason:
                client.get_logger().error(f'return to start failed: {reason}')
                break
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
        'cancel a running task and measure the stop time',
        default_trials=10, argv=argv)
    report = run_scenario(config)
    return 0 if report.meets_vr2() else 1
