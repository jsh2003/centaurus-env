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
Scenario test_task: run the complete coordinated task (SD5.5, FR-3, FR-7, VR-2).

Owner role: verification (Rico) with the module owners.

How it is used:
    Run by a human against a running system started with
    `ros2 launch centaurus_bringup centaurus.launch.py target:=sim` (VR-1: always in the Digital
    Twin first), later with target:=real under the lab safety guidelines. Never from GitHub-hosted
    CI; in the Digital Twin it also runs in L3 (scripts/l3/run_l3.sh, self-hosted, docs/TESTING.md).
    `ros2 run centaurus_tests test_task --target sim --trials 10`

Talks to (operator interfaces only, names from the bringup config):
    /centaurus/execute_task (ExecuteTask action), /centaurus/task_status (TaskStatus),
    /centaurus/arm/move_arm (MoveArm), /centaurus/base/move_base (MoveBase), /centaurus/reset
    (Trigger).
Writes:
    results/test_task/test_task.csv and test_task.md via centaurus_tests.report.ScenarioReport.

Deliberately NOT done here:
    Not collected by colcon test (pytest testpaths = test). No external measurement — on hardware
    the script pauses and asks the operator to type the externally measured error (CLAUDE.md §6).

Called by: a human via ros2 run. Calls: centaurus_tests.report and ROS action clients.
Units and frames: m, deg, s; CSV columns carry the unit suffix (_m, _deg, _s).
"""

import math
import time

from centaurus_interfaces.action import ExecuteTask
from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import (git_commit, quaternion_for_axis, start,
                                              task_frame_from, tool_axis_angles_deg)
from centaurus_tests.scenarios.common import parse_args, ScenarioConfig
import numpy as np

DOWN = (0.0, 0.0, -1.0)
# Ten targets in the task frame (x forward, y left, z up from the floor below base_link at the
# start, ADR-013) [m] and tool axes; chosen inside the free area of the warehouse world in front
# of and left of the spawn point (a standing person at (1.0, -1.0), a shelf at (0.4, -2.0)).
TARGETS = (
    ((1.20, 0.00, 0.60), DOWN),
    ((1.20, 0.30, 0.50), DOWN),
    ((1.00, 0.50, 0.70), DOWN),
    ((1.40, 0.20, 0.40), DOWN),
    ((1.30, 0.00, 0.80), (1.0, 0.0, 0.0)),
    ((1.10, 0.40, 0.60), (0.94, 0.34, 0.0)),
    ((1.50, 0.10, 0.55), DOWN),
    ((1.00, 0.20, 0.45), DOWN),
    ((1.20, 0.60, 0.65), DOWN),
    ((1.30, 0.30, 0.75), (0.71, 0.0, -0.71)),
)
POSITION_TOLERANCE_M = 0.10  # VR-2 sphere radius
AXIS_TOLERANCE_DEG = 5.0     # VR-2 tool-axis tolerance

CRITERION = ('success, end-effector point within a 10 cm sphere and tool axis within 5 deg '
             '(angle to the XY plane and heading in it) - measured with the Gazebo pose in '
             'the sim, typed in by the operator on the robot (VR-2)')


def _unit(v):
    """Return v / |v| as a numpy array."""
    a = np.array(v, dtype=float)
    return a / np.linalg.norm(a)


def run_trial(client, config: ScenarioConfig, position, axis):
    """
    Run one ExecuteTask and evaluate it (Gazebo pose in the sim, operator input on the robot).

    Parameters
    ----------
    client
        ScenarioClient.
    config
        Scenario settings.
    position
        Target flange centre (x, y, z) [m] in the task frame.
    axis
        Target tool axis in the task frame (unit vector).

    Returns
    -------
    tuple
        (row: dict, passed: bool).

    """
    axis = _unit(axis)
    goal = ExecuteTask.Goal()
    goal.target.header.frame_id = client.cfg['centaurus.task_frame_id']
    goal.target.pose.position.x, goal.target.pose.position.y, goal.target.pose.position.z = (
        float(v) for v in position)
    q = quaternion_for_axis(axis)
    o = goal.target.pose.orientation
    o.x, o.y, o.z, o.w = q
    task_world = task_frame_from(client.truth()['base_link']) if config.target == 'sim' else None
    started = time.monotonic()
    states = []
    handle = client.send(client.execute, goal,
                         feedback=lambda f: states.append(f.feedback.state)
                         if not states or states[-1] != f.feedback.state else None)
    row = {'x_m': position[0], 'y_m': position[1], 'z_m': position[2],
           'axis': '({:.2f}, {:.2f}, {:.2f})'.format(*axis)}
    if not handle.accepted:
        row['reason'] = 'goal rejected'
        return row, False
    result = client.result(handle, config.timeout_s)
    row['duration_s'] = round(time.monotonic() - started, 1)
    row['success'] = result.success
    row['estimate_error_m'] = round(result.position_error_m, 4)
    row['estimate_axis_deg'] = round(result.orientation_error_deg, 2)
    row['states'] = '>'.join(states)
    if not result.success:
        row['reason'] = result.reason
        return row, False
    if config.target == 'sim':
        time.sleep(0.5)
        tip = client.truth()['tip']
        target_world = task_world @ np.array([*position, 1.0])
        error_m = float(np.linalg.norm(tip[:3, 3] - target_world[:3]))
        achieved_axis = task_world[:3, :3].T @ tip[:3, 2]
        source = 'gazebo'
    else:
        error_m = float(input('measured end-effector distance to the target [m]: '))
        achieved_axis = _unit([float(v) for v in input(
            'measured tool axis in the task frame "x y z": ').split()])
        source = 'operator'
    elevation, heading = tool_axis_angles_deg(achieved_axis)
    want_elevation, want_heading = tool_axis_angles_deg(axis)
    tilt_error = abs(elevation - want_elevation)
    heading_error = (abs(math.remainder(heading - want_heading, 360.0))
                     if not math.isnan(want_heading) and not math.isnan(heading) else 0.0)
    # The heading of a (near) vertical target axis is not defined: then only the tilt counts.
    if math.isnan(want_heading) or abs(want_elevation) > 90.0 - AXIS_TOLERANCE_DEG:
        heading_error = 0.0
    row.update({'source': source, 'error_m': round(error_m, 4),
                'tilt_error_deg': round(tilt_error, 2),
                'heading_error_deg': round(heading_error, 2),
                'axis_angle_deg': round(math.degrees(math.acos(max(-1.0, min(1.0, float(
                    np.dot(achieved_axis, axis)))))), 2)})
    passed = (error_m <= POSITION_TOLERANCE_M and tilt_error <= AXIS_TOLERANCE_DEG
              and heading_error <= AXIS_TOLERANCE_DEG)
    return row, passed


def run_scenario(config: ScenarioConfig) -> ScenarioReport:
    """
    Run all trials of test_task and return the filled report.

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
    report = ScenarioReport('test_task', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'commit': git_commit(), 'targets (task frame, ADR-013)': str(TARGETS),
                             'criterion': CRITERION})
    try:
        reason = client.return_to(client.base_pose())
        if reason:
            raise RuntimeError(f'cannot prepare the robot: {reason}')
        start_pose = client.base_pose()
        for trial in range(config.trials):
            position, axis = TARGETS[trial % len(TARGETS)]
            row, passed = run_trial(client, config, position, axis)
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
        'run the complete coordinated task',
        default_trials=10, argv=argv)
    report = run_scenario(config)
    return 0 if report.meets_vr2() else 1
