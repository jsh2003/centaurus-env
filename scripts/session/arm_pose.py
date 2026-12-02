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
Arm-pose guard of the session script (lab runbook 5.4, SR-6, FR-6).

    arm_pose.py classify J1 .. J7               (degrees) -> transport | home | park |
                                                           out_of_limits | other
    arm_pose.py allowed arm NAME J1 .. J7       exit 0 if MoveArm NAME may be sent
    arm_pose.py allowed task|base J1 .. J7      exit 0 if the command may be sent
    arm_pose.py arrived NAME J1 .. J7           exit 0 if every joint is within ARRIVED_DEG of
                                                the named pose (check after a MoveArm, F1)

Rules (runbook 5.4, docs/ROBOT_LAB_GUIDE.md, results/2026-11-30/park_steps_digital_twin.md):
    park, out_of_limits   refused for arm, base and task. Park is the power-off pose with the
                          wrist on the plate; out_of_limits = J2 / J4 / J6 beyond the software
                          limits (common.yaml 120 / 145 / 120 deg).
    arm NAME              from transport or home: allowed (validated on the robot). From any
                          other pose: allowed only if the DIRECT joint path to NAME passes the
                          envelope check below (the FR-6 path check is off on the robot, so
                          nothing else checks it).
    task                  task_server first moves the arm to transport (the same direct move),
                          then drives: from transport allowed; from another pose only if the
                          path to transport passes the envelope check.
    base                  only from transport (SR-6; base_interface refuses otherwise too).
    Envelope check (3D Gen3 model of arm_interface, controller joint path sampled 201 times):
        elbow, wrist joints and flange >= MIN_HEIGHT_M above the arm base (the plate surface),
        no point more than MAX_BEHIND_M behind the arm base, none above MAX_HEIGHT_M.
        Reference: home <-> transport stays >= 0.338 m high and <= 0.144 m behind;
        park -> transport dips 0.015 m below the plate and swings 0.82 m behind (refused).
Needs the workspace sourced for the envelope check (centaurus_arm); classify works without.
Tested by scripts/session/tests/test_arm_pose.py.
"""
import math
import sys

NEAR_DEG = 15.0
# F1 (26 Nov, again 1 Dec 2026): on R100-0135 the arm controller reports success at the end of the
# trajectory time even when the Kinova is in fault and has not moved, so the session script reads
# the joints after every MoveArm and compares them with the goal.
ARRIVED_DEG = 2.0
CONTINUOUS = (True, False, True, False, True, False, True)
SOFT_LIMIT_DEG = (None, 120.0, None, 145.0, None, 120.0, None)  # common.yaml soft limits
MIN_HEIGHT_M = 0.15   # elbow / wrist / flange above the plate: actuator radius ~0.05 m + margin
MAX_BEHIND_M = 0.30   # behind the arm base: stays over the platform (arm base 0.215 m forward)
MAX_HEIGHT_M = 1.00   # overhead cables in the lab (runbook 8.1: exit step b reaches 1.06 m)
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


def arrival_errors(joints, name):
    """Return the per-joint errors [deg] of seven measured joints to the named pose NAME."""
    return [joint_error(m, e, c) for m, e, c in zip(joints, POSES[name], CONTINUOUS)]


def arrived(joints, name):
    """Return True if every joint is within ARRIVED_DEG of the named pose NAME."""
    return all(abs(e) <= ARRIVED_DEG for e in arrival_errors(joints, name))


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


def path_problem(start_deg, goal_deg):
    """
    Return '' if the direct joint path start -> goal stays in the envelope, else the reason.

    The controller drives continuous joints the short way (joint_path.effective_goal); the path
    is the linear joint interpolation it follows, sampled 201 times through the Gen3 chain.
    """
    try:
        import numpy as np
        from centaurus_arm.core.joint_path import continuous_mask, effective_goal
        from centaurus_arm.core.kinematics import gen3_chain
    except ImportError:
        return 'envelope check not available (source the workspace with centaurus_arm)'
    inf = math.inf
    mask = continuous_mask([-inf, -2.41, -inf, -2.66, -inf, -2.23, -inf],
                           [inf, 2.41, inf, 2.66, inf, 2.23, inf])
    a = np.array([math.radians(v) for v in start_deg])
    b = np.array(effective_goal(a, [math.radians(v) for v in goal_deg], mask))
    chain = gen3_chain('')
    for frac in np.linspace(0.0, 1.0, 201):
        frames, tip = chain._frames(a + (b - a) * frac)
        low = [('elbow', frames[3][:3, 3]), ('wrist', frames[5][:3, 3]),
               ('J7', frames[6][:3, 3]), ('flange', tip[:3, 3])]
        for name, p in low:
            if p[2] < MIN_HEIGHT_M:
                return (f'{name} {p[2]:.3f} m above the plate at {frac:.0%} of the direct move '
                        f'(< {MIN_HEIGHT_M} m)')
        for p in [f[:3, 3] for f in frames] + [tip[:3, 3]]:
            if -p[0] > MAX_BEHIND_M:
                return f'{-p[0]:.2f} m behind the arm base at {frac:.0%} (> {MAX_BEHIND_M} m)'
            if p[2] > MAX_HEIGHT_M:
                return f'{p[2]:.2f} m high at {frac:.0%} (> {MAX_HEIGHT_M} m, overhead cables)'
    return ''


def allowed(command, joints, target=None):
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
    if command == 'arm':
        if target not in POSES:
            return False, f'unknown named pose {target}'
        if pose in POSES:
            return True, ''
        problem = path_problem(joints, POSES[target])
        return (False, f'direct move to {target} not safe: {problem}') if problem else (True, '')
    if command == 'task':
        if pose == 'transport':
            return True, ''
        problem = path_problem(joints, POSES['transport'])
        return ((False, f'the task starts with a direct move to transport, not safe: {problem}')
                if problem else (True, ''))
    if command == 'base':
        if pose == 'transport':
            return True, ''
        return False, f'arm pose {pose}: base only from transport (SR-6); run robot arm transport'
    return False, f'unknown command {command}'


def main(argv):
    """Command-line entry: classify or allowed."""
    if len(argv) == 8 and argv[0] == 'classify':
        print(classify([float(v) for v in argv[1:]]))
        return 0
    if len(argv) == 9 and argv[0] == 'arrived':
        if argv[1] not in POSES:
            print(f'unknown named pose {argv[1]}')
            return 2
        joints = [float(v) for v in argv[2:]]
        errors = arrival_errors(joints, argv[1])
        print('arrival check [deg]: '
              + '  '.join(f'J{i + 1} {e:+.1f}' for i, e in enumerate(errors)))
        if arrived(joints, argv[1]):
            print(f'arrived at {argv[1]}: every joint within {ARRIVED_DEG} deg')
            return 0
        print(f'NOT at {argv[1]}: largest joint error {max(abs(e) for e in errors):.1f} deg')
        return 1
    if len(argv) == 10 and argv[0] == 'allowed' and argv[1] == 'arm':
        ok, reason = allowed('arm', [float(v) for v in argv[3:]], argv[2])
        if not ok:
            print(reason)
        return 0 if ok else 1
    if len(argv) == 9 and argv[0] == 'allowed' and argv[1] != 'arm':
        ok, reason = allowed(argv[1], [float(v) for v in argv[2:]])
        if not ok:
            print(reason)
        return 0 if ok else 1
    print(__doc__.split('\n')[1])
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
