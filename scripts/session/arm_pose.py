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
Classify the arm pose for the session script (lab runbook §5.4, SR-6).

    arm_pose.py classify J1 .. J7   (degrees) -> transport | home | park | out_of_limits | other
    arm_pose.py allowed COMMAND J1 .. J7          -> exit 0 if the session script may send it

Rules (runbook §5.4, docs/ROBOT_LAB_GUIDE.md, results/2026-11-30/park_steps_digital_twin.md):
    out_of_limits      J2, J4 or J6 beyond the software limits (common.yaml 120 / 145 / 120)
    transport / home   every joint within NEAR_DEG of the pose (continuous joints 1, 3, 5, 7
                       compared modulo 360 deg, so J3 -178.8 equals 180)
    park               the technician form (J2 < -60, J4 > 60, J6 > 60) or the mirror form
                       (J2 > 60, J4 < -60, J6 < -60): wrist on the plate
    arm NAME           only from transport or home (a direct named-pose move from anywhere
                       else, park above all, is not path-checked: the check is off on the robot)
    base, task         only from transport (SR-6; task_server moves the arm to transport first,
                       which is the same direct move)
    park               always allowed here; scripts/lab/park_steps.py checks the step start itself
Pure Python, no ROS; tested by scripts/session/tests/test_arm_pose.py.
"""
import sys

NEAR_DEG = 15.0
CONTINUOUS = (True, False, True, False, True, False, True)
SOFT_LIMIT_DEG = (None, 120.0, None, 145.0, None, 120.0, None)  # common.yaml soft limits
POSES = {
    'transport': (0.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0),
    'home': (0.0, 15.0, 180.0, -130.0, 0.0, 55.0, 90.0),
}


def joint_error(measured, expected, continuous):
    """Return measured - expected in degrees, modulo 360 for a continuous joint."""
    err = measured - expected
    if continuous:
        err = (err + 180.0) % 360.0 - 180.0
    return err


def classify(joints):
    """Return transport, home, park, out_of_limits or other for seven joint angles [deg]."""
    if any(lim is not None and abs(q) > lim for q, lim in zip(joints, SOFT_LIMIT_DEG)):
        return 'out_of_limits'
    for name, pose in POSES.items():
        if all(abs(joint_error(m, e, c)) <= NEAR_DEG for m, e, c in zip(joints, pose, CONTINUOUS)):
            return name
    j2, j4, j6 = joints[1], joints[3], joints[5]
    if (j2 < -60 and j4 > 60 and j6 > 60) or (j2 > 60 and j4 < -60 and j6 < -60):
        return 'park'
    return 'other'


def allowed(command, joints):
    """Return (ok, reason) for a session-script command from this arm pose."""
    pose = classify(joints)
    if command == 'park':
        return True, ''
    if pose == 'park':
        return False, ('arm in park (wrist on the plate): only the park steps may run (run '
                       'robot park SEQUENCE STEP); a direct move drives the flange into the plate')
    if pose == 'out_of_limits':
        return False, ('a joint is beyond the software limit (runbook 5.4): STOP, no ROS arm '
                       'command; the arm owner moves it back with the driver stopped')
    if command == 'arm' and pose not in ('transport', 'home'):
        return False, (f'arm pose {pose}: a named pose only from transport or home (runbook 5.4); '
                       'the owner moves it back with the driver stopped')
    if command in ('base', 'task') and pose != 'transport':
        return False, (f'arm pose {pose}: {command} only from transport (SR-6); '
                       'run robot arm transport first')
    if command not in ('arm', 'base', 'task'):
        return False, f'unknown command {command}'
    return True, ''


def main(argv):
    """Command-line entry: classify or allowed."""
    if len(argv) == 8 and argv[0] == 'classify':
        print(classify([float(v) for v in argv[1:]]))
        return 0
    if len(argv) == 9 and argv[0] == 'allowed':
        ok, reason = allowed(argv[1], [float(v) for v in argv[2:]])
        if not ok:
            print(reason)
        return 0 if ok else 1
    print(__doc__.split('\n')[1])
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
