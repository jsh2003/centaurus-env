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
Scenario moveit_gate: re-run the MoveIt gate of 17 Nov with the names of the target (FR-3, FR-6).

Owner role: arm motion layer (Lartey); verification (Rico).

How it is used:
    Against a running system (`centaurus_sim.launch.py`, later the robot with MoveIt):
    `ros2 run centaurus_tests moveit_gate --target sim --trials 40 --seed 7`.
    Read-only: nothing moves.

What it does (docs/2026-11-17_moveit_gate.md, item 6 "re-run tool"):
    draws random joint states inside the software joint limits (arm.soft_joint_*_deg), keeps the
    collision-free ones (arm.state_validity_service), computes their tip pose with MoveIt FK
    (arm.fk_service) as the target, asks OUR arm_interface for an arm goal
    (centaurus.compute_arm_goal_service, i.e. the IK backend in use incl. roll sampling and the
    software limits), and checks the answer with FK: position and tool-axis error, time.

Writes: results/moveit_gate/moveit_gate.csv and .md (ScenarioReport).
Units and frames: m, deg, s; poses in arm.base_frame.
"""

import argparse
import math
import random
import time

from centaurus_interfaces.srv import ComputeArmGoal
from centaurus_tests.report import ScenarioReport
from centaurus_tests.scenarios.client import git_commit, matrix, quaternion_for_axis, start
from centaurus_tests.scenarios.common import parse_args
from moveit_msgs.srv import GetPositionFK, GetStateValidity
import numpy as np

POSITION_LIMIT_M = 0.001   # gate: solution within 1 mm of the target
AXIS_LIMIT_DEG = 0.1       # gate: tool axis within 0.1 deg
CRITERION = ('every collision-free target inside the software limits is solved by '
             'ComputeArmGoal within 1 mm and 0.1 deg (checked with MoveIt FK)')


def _call(client, service, request, timeout_s: float = 10.0):
    """Call a service; retry once after a timeout (MoveIt may be busy for a moment)."""
    try:
        return client.wait(service.call_async(request), timeout_s)
    except TimeoutError:
        return client.wait(service.call_async(request), timeout_s)


def _fk(client, fk, joints):
    """Return the 4x4 tip pose of 7 joints from MoveIt GetPositionFK (arm base frame)."""
    request = GetPositionFK.Request(fk_link_names=[client.cfg['arm.tip_link']])
    request.header.frame_id = client.cfg['arm.base_frame']
    request.robot_state.is_diff = True
    request.robot_state.joint_state.name = list(client.joint_names)
    request.robot_state.joint_state.position = [float(v) for v in joints]
    response = _call(client, fk, request)
    pose = response.pose_stamped[0].pose
    return matrix((pose.position.x, pose.position.y, pose.position.z),
                  (pose.orientation.x, pose.orientation.y, pose.orientation.z,
                   pose.orientation.w))


def _valid(client, validity, joints) -> bool:
    """Return True if MoveIt reports the joint state collision-free."""
    request = GetStateValidity.Request(group_name=client.cfg['arm.moveit_group'])
    request.robot_state.is_diff = True
    request.robot_state.joint_state.name = list(client.joint_names)
    request.robot_state.joint_state.position = [float(v) for v in joints]
    return bool(_call(client, validity, request).valid)


def _random_joints(rng: random.Random, client) -> list[float]:
    """Draw 7 joint angles inside the software limits (continuous joints in [-pi, pi])."""
    lower = client.cfg['arm.soft_joint_lower_deg']
    upper = client.cfg['arm.soft_joint_upper_deg']
    joints = []
    for lo, hi in zip(lower, upper):
        lo = -180.0 if math.isinf(lo) else lo
        hi = 180.0 if math.isinf(hi) else hi
        joints.append(math.radians(rng.uniform(lo, hi)))
    return joints


def main(argv: list[str] | None = None) -> int:
    """
    Run the gate and return 0 if every target passed.

    Parameters
    ----------
    argv
        Command-line arguments without the program name (None = sys.argv[1:]).

    Returns
    -------
    int
        0 if all targets passed, else 1.

    """
    extra = argparse.ArgumentParser(add_help=False)
    extra.add_argument('--seed', type=int, default=7)
    known, rest = extra.parse_known_args(argv)
    config = parse_args('re-run the MoveIt gate (read-only)', default_trials=40, argv=rest)
    client = start(config.target)
    c = client.cfg
    fk = client.create_client(GetPositionFK, c['arm.fk_service'])
    validity = client.create_client(GetStateValidity, c['arm.state_validity_service'])
    ik = client.create_client(ComputeArmGoal, c['centaurus.compute_arm_goal_service'])
    for name, service in (('fk', fk), ('validity', validity), ('compute_arm_goal', ik)):
        if not service.wait_for_service(timeout_sec=10.0):
            print(f'{name} service not available')
            return 1
    report = ScenarioReport('moveit_gate', config.results_dir,
                            {'target': config.target, 'trials': config.trials,
                             'seed': known.seed, 'commit': git_commit(),
                             'criterion': CRITERION},
                            required_pass_rate=1.0, required_trials=1, verdict_name='gate')
    rng = random.Random(known.seed)
    try:
        while len(report.rows) < config.trials:
            joints = _random_joints(rng, client)
            if not _valid(client, validity, joints):
                continue
            target = _fk(client, fk, joints)
            request = ComputeArmGoal.Request()
            request.target.header.frame_id = c['arm.base_frame']
            p, q = request.target.pose.position, request.target.pose.orientation
            p.x, p.y, p.z = (float(v) for v in target[:3, 3])
            q.x, q.y, q.z, q.w = quaternion_for_axis(target[:3, 2])
            started = time.monotonic()
            response = client.wait(ik.call_async(request), 30.0)
            row = {'solve_s': round(time.monotonic() - started, 3), 'success': response.success}
            if not response.success:
                report.add_trial(False, reason=response.reason, **row)
                continue
            achieved = _fk(client, fk, response.joint_positions)
            error_m = float(np.linalg.norm(achieved[:3, 3] - target[:3, 3]))
            axis_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(
                np.dot(achieved[:3, 2], target[:3, 2]))))))
            row.update({'error_m': round(error_m, 6), 'axis_deg': round(axis_deg, 4)})
            report.add_trial(error_m <= POSITION_LIMIT_M and axis_deg <= AXIS_LIMIT_DEG, **row)
    finally:
        report.write_csv()
        report.write_markdown()
        client.close()
    return 0 if report.meets_criterion() else 1
