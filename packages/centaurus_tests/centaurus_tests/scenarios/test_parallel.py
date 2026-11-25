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
Scenario test_parallel: command arm and base at the same time 5 times in a row (SD5.5, FR-1).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
    `ros2 run centaurus_tests test_parallel --target sim --trials 5`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_parallel/test_parallel.csv and test_parallel.md via
    centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

import math
import threading
import time

from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, start
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig

NUDGE_RAD = 0.03  # joint-7 change of the arm move in (a), below arm.transport_tolerance_rad
OUR_NODES = {'arm_interface', 'base_interface', 'task_server'}

CRITERION = ('(a) arm move that stays in the transport posture + base goal at the same time:'
             ' both succeed; (b) arm to home + base goal at the same time: arm succeeds, '
             'base refuses or stops with the SR-6 reason; all nodes alive (FR-1, SR-6)')


def _our_nodes(client) -> set[str]:
    """Return which of our three nodes are in the ROS graph."""
    return {name for name in client.get_node_names() if name in OUR_NODES}


def _parallel(client, config: ScenarioConfig, arm_target, base_goal):
    """
    Send an arm move and a base goal at the same moment; return (arm ok, (base ok, reason)).

    Parameters
    ----------
    client
        ScenarioClient.
    config
        Scenario settings.
    arm_target
        Named pose (str) or 7 joint angles [rad].
    base_goal
        (frame_id, x, y, yaw) in the odometry frame.

    Returns
    -------
    tuple
        (arm_ok, (base_ok, base_reason)).

    """
    out = {}

    def arm():
        if isinstance(arm_target, str):
            out['arm'] = client.move_arm_to(arm_target, duration_s=8.0,
                                            timeout_s=config.timeout_s)
        else:
            out['arm'] = client.move_arm_to(joints=arm_target, duration_s=8.0,
                                            timeout_s=config.timeout_s)
    thread = threading.Thread(target=arm)
    thread.start()
    accepted, result = client.drive_base(*base_goal, timeout_s=config.timeout_s)
    thread.join(config.timeout_s)
    arm_accepted, arm_result = out.get('arm', (False, None))
    arm_ok = bool(arm_accepted and arm_result and arm_result.success)
    base_ok = bool(accepted and result and result.success)
    return arm_ok, (base_ok, result.reason if result else 'goal rejected')


def run_scenario(config: ScenarioConfig) -> ScenarioReport:
    """
    Run all trials of test_parallel and return the filled report.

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
    report = ScenarioReport('test_parallel', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'commit': git_commit(),
                             'criterion': CRITERION},
                            required_pass_rate=1.0, required_trials=5, verdict_name='FR-1')
    try:
        reason = client.return_to(client.base_pose())
        if reason:
            raise RuntimeError(f'cannot prepare the robot: {reason}')
        start_pose = client.base_pose()
        nodes_before = _our_nodes(client)
        for trial in range(config.trials):
            row = {}
            transport = list(client.cfg['arm.named_poses.transport'])
            nudged = list(transport)
            nudged[6] += NUDGE_RAD  # joint 7 only: still inside the transport tolerance
            frame_id, x, y, yaw = start_pose
            goal = (frame_id, x + math.cos(yaw) * 0.3, y + math.sin(yaw) * 0.3, yaw)
            arm_a, base_a = _parallel(client, config, nudged, goal)
            row['a_arm_ok'] = arm_a
            row['a_base_ok'] = base_a[0]
            client.move_arm_to('transport', duration_s=8.0, timeout_s=config.timeout_s)
            time.sleep(0.5)
            client.drive_base(*start_pose, timeout_s=config.timeout_s)
            arm_b, base_b = _parallel(client, config, 'home', goal)
            row['b_arm_ok'] = arm_b
            row['b_base_refused'] = (not base_b[0]) and 'SR-6' in base_b[1]
            row['b_base_reason'] = base_b[1]
            nodes_after = _our_nodes(client)
            row['nodes_alive'] = nodes_before <= nodes_after
            passed = (arm_a and base_a[0] and arm_b and row['b_base_refused']
                      and row['nodes_alive'])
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
        'command arm and base at the same time 5 times in a row',
        default_trials=5, argv=argv)
    report = run_scenario(config)
    # FR-1: different commands at the same time 5 times in a row -> every trial must pass
    return 0 if report.meets_vr2(min_pass_rate=1.0, min_trials=5) else 1
