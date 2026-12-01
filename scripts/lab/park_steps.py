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
Park-pose steps of the lab runbook §8.1 as MoveArm joint goals (D7, SR-6, FR-6, ADR-011).

Park (the power-off pose, wrist on the plate) cannot be left or reached with one named-pose move:
the direct joint path drives the flange into the plate. This tool holds the step sequences of the
runbook, checks them offline with the kinematics of arm_interface, and sends ONE step at a time.

    python3 park_steps.py --check                      # offline, nothing is sent
    python3 park_steps.py --send exit a --target sim   # one step, after a typed "yes"

Sequences (degrees, joint order 1..7):
    exit      technician park (J2 -84.3, J4 +93.4, J6 +92.4) -> a lift J2 -> b elbow over the top
              -> c home. One-time: afterwards only the mirror form is used.
    shutdown  transport -> t1 (J1 90) -> t2 (J1 179) -> prepark (95 % of the way to the mirror
              park, wrist a few cm above the plate). J1 is turned in two halves: arm_interface
              refuses 0 -> 179 deg in one goal as a near half turn (ADR-011). The software stops at
              pre-park (option A, Rico 1 Dec): full park is a contact pose in the model
              (results/2026-11-30/park_steps_digital_twin.md). Then a pad under the wrist and
              power off.
    startup   the shutdown steps backwards, ending in transport. Its first step also starts from
              the pose the unpowered arm settles into on the pad: anywhere on the joint segment
              from pre-park to the mirror park, within START_TOLERANCE_DEG.
    tech_enter  Digital Twin only: the exit steps backwards (home -> technician park), to rehearse
              the exit in the sim. Refused with --target real.

--send checks before sending that the measured joints are within START_TOLERANCE_DEG of the step's
start (continuous joints compared modulo 360), so a step can only run from where it is meant to.
After the result it reads the joints again and reports whether the arm is within
GOAL_TOLERANCE_DEG of the goal: on R100-0135 the controller reports success at the end of the
trajectory time even when the Kinova is in fault and has not moved (F1, 26 Nov and 1 Dec), so the
success flag alone is not trusted. It never sends a named pose and never chains steps.

Lab tool (scripts/lab/README.md): not part of the coordination software, not run by CI.
Digital Twin first (VR-1), then the robot on blocks, safety person with both e-stops, >= 15 s per
step, Kinova e-stop in hand, overhead cables checked before exit step b (up to 1.06 m).
Needs a sourced workspace with centaurus_arm and centaurus_bringup (the robot or the laptop VM).
"""

import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

DEG = math.pi / 180.0
START_TOLERANCE_DEG = 5.0
GOAL_TOLERANCE_DEG = 2.0  # arrival check after the result (F1: success without arrival)
SETTLE_S = 1.0  # wait after the result before the arrival check
MIN_DURATION_S = 15.0  # runbook §8.1: at least 15 s per step (software minimum 8 s, SR-3)

TRANSPORT = (0.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0)
HOME = (0.0, 15.0, 180.0, -130.0, 0.0, 55.0, 90.0)
PARK_TECH = (0.0, -84.3, 180.0, 93.4, 0.0, 92.4, 90.0)
PARK_MIRROR = (179.0, 83.0, 180.0, -93.4, 0.0, -92.4, 90.0)
# 95 % of the fold from t2 to the mirror park: collision-free with the FR-6 path check on, ran both
# ways in the Digital Twin on 30 Nov (results/2026-11-30/park_steps_digital_twin.md).
PRE_PARK = (179.0, 77.8, 180.0, -95.9, 0.0, -90.3, 90.0)

# name -> list of (step, start, goal)
SEQUENCES = {
    'exit': [
        ('a', PARK_TECH, (0.0, 0.0, 180.0, 93.4, 0.0, 92.4, 90.0)),
        ('b', (0.0, 0.0, 180.0, 93.4, 0.0, 92.4, 90.0), (0.0, 0.0, 180.0, -93.4, 0.0, 92.4, 90.0)),
        ('c', (0.0, 0.0, 180.0, -93.4, 0.0, 92.4, 90.0), HOME),
    ],
    'shutdown': [
        ('t1', TRANSPORT, (90.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0)),
        ('t2', (90.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0),
         (179.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0)),
        ('prepark', (179.0, -20.0, 180.0, -144.0, 0.0, -50.0, 90.0), PRE_PARK),
    ],
}
SEQUENCES['startup'] = [(f'{name}-back', goal, start)
                        for name, start, goal in reversed(SEQUENCES['shutdown'])]
# Extra start poses a step accepts besides its own start: after power-off at pre-park the arm
# settles onto the pad, somewhere between pre-park and the mirror park (J2 up to +5 deg).
SETTLE_SAMPLES = 21
ALT_STARTS = {
    ('startup', 'prepark-back'): [
        tuple(p + (q - p) * k / (SETTLE_SAMPLES - 1) for p, q in zip(PRE_PARK, PARK_MIRROR))
        for k in range(SETTLE_SAMPLES)
    ],
}
# Digital Twin only: the exit steps backwards, from home into the technician park form, so that
# the one-time exit can be rehearsed in the sim (the sim arm never starts in park).
SEQUENCES['tech_enter'] = [(f'{name}-back', goal, start)
                           for name, start, goal in reversed(SEQUENCES['exit'])]
SIM_ONLY = ('tech_enter',)

# Clearpath URDF limits of the Gen3 (CLAUDE.md §4): J2, J4, J6 revolute, the others continuous.
URDF_LOWER = (-math.inf, -2.41, -math.inf, -2.66, -math.inf, -2.23, -math.inf)
URDF_UPPER = (math.inf, 2.41, math.inf, 2.66, math.inf, 2.23, math.inf)


def bringup_config(target):
    """Return (common arm/centaurus parameters, target arm parameters) from centaurus_bringup."""
    from ament_index_python.packages import get_package_share_directory
    share = os.path.join(get_package_share_directory('centaurus_bringup'), 'config')

    def params(name):
        with open(os.path.join(share, name)) as f:
            return yaml.safe_load(f)['/**']['ros__parameters']
    common, tgt = params('common.yaml'), params(f'{target}.yaml')
    return common, tgt


def radians(step):
    """Return a step's joint angles in radians."""
    return np.array([v * DEG for v in step])


def check_step(start, goal, soft_lower, soft_upper, margin_rad):
    """Return (accepted, reason, envelope dict) for one step, as arm_interface would see it."""
    from centaurus_arm.core import limits
    from centaurus_arm.core.joint_path import continuous_mask, effective_goal, half_turn_problem
    from centaurus_arm.core.kinematics import gen3_chain
    chain = gen3_chain('')
    a, b = radians(start), radians(goal)
    mask = continuous_mask(URDF_LOWER, URDF_UPPER)
    lim = limits.check_move_limits(a, b, soft_lower, soft_upper, URDF_LOWER, URDF_UPPER)
    half = half_turn_problem(a, b, mask, margin_rad)
    reason = half or ('' if lim.ok else lim.reason)
    g = np.array(effective_goal(a, b, mask))
    env = {'highest_m': -9.0, 'behind_m': 0.0, 'wrist_lowest_m': 9.0, 'flange_lowest_m': 9.0}
    for s in np.linspace(0.0, 1.0, 201):
        frames, tip = chain._frames(a + (g - a) * s)
        points = [f[:3, 3] for f in frames] + [tip[:3, 3]]
        env['highest_m'] = max(env['highest_m'], max(p[2] for p in points))
        env['behind_m'] = max(env['behind_m'], max(-p[0] for p in points))
        env['wrist_lowest_m'] = min(env['wrist_lowest_m'], frames[5][2, 3])
        env['flange_lowest_m'] = min(env['flange_lowest_m'], tip[2, 3])
    end = chain.tip_pose(g)[:3, 3]
    env['end_flange'] = tuple(round(float(v), 3) for v in end)
    return not reason, reason, env


def do_check(target):
    """Print every step of every sequence with its envelope and arm_interface verdict."""
    common, _ = bringup_config(target)
    arm = common['arm']
    soft_lower = [v * DEG if math.isfinite(v) else v for v in arm['soft_joint_lower_deg']]
    soft_upper = [v * DEG if math.isfinite(v) else v for v in arm['soft_joint_upper_deg']]
    margin = float(arm.get('half_turn_margin_rad', 0.1))
    ok_all = True
    for seq, steps in SEQUENCES.items():
        print(f'== {seq}')
        for name, start, goal in steps:
            ok, reason, env = check_step(start, goal, soft_lower, soft_upper, margin)
            ok_all &= ok
            print(f"  {name:9s} {'accepted' if ok else 'REFUSED: ' + reason}")
            print(f"            highest {env['highest_m']:.3f} m, behind the arm base "
                  f"{env['behind_m']:.3f} m, wrist joint lowest {env['wrist_lowest_m']:.3f} m, "
                  f"flange lowest {env['flange_lowest_m']:.3f} m, end flange {env['end_flange']}")
    print('Heights are joint axes above the arm base (plate surface); actuators are a few cm '
          'thick. Cables, antenna and e-stop box are not in the model.')
    return 0 if ok_all else 1


def wrapped_error_deg(measured_rad, expected_deg, continuous):
    """Return the joint error in degrees (modulo 360 for continuous joints)."""
    err = measured_rad / DEG - expected_deg
    if continuous:
        err = (err + 180.0) % 360.0 - 180.0
    return err


def pose_errors_deg(measured_rad, pose_deg, continuous):
    """Return the per-joint errors in degrees between measured joints (rad) and a pose (deg)."""
    return [wrapped_error_deg(m, p, c) for m, p, c in zip(measured_rad, pose_deg, continuous)]


def best_start(measured_rad, candidates, continuous):
    """Return (largest joint error in degrees, candidate) for the candidate closest to the arm."""
    best = None
    for cand in candidates:
        worst = max(abs(e) for e in pose_errors_deg(measured_rad, cand, continuous))
        if best is None or worst < best[0]:
            best = (worst, cand)
    return best


def do_send(seq, step_name, target, duration_s):
    """Send ONE step as a MoveArm joint goal after the start-pose check and a typed 'yes'."""
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from centaurus_interfaces.action import MoveArm

    steps = {name: (start, goal) for name, start, goal in SEQUENCES[seq]}
    if step_name not in steps:
        print(f'unknown step {step_name!r} in {seq}: {list(steps)}')
        return 2
    if duration_s < MIN_DURATION_S:
        print(f'duration {duration_s} s < {MIN_DURATION_S} s (runbook §8.1): refused')
        return 2
    if seq in SIM_ONLY and target != 'sim':
        print(f'{seq} is for the Digital Twin only: refused for target {target}')
        return 2
    start, goal = steps[step_name]
    common, tgt = bringup_config(target)
    prefix = tgt['arm'].get('joint_prefix', '')
    names = [f'{prefix}joint_{i}' for i in range(1, 8)]
    action = common['centaurus']['move_arm_action']

    rclpy.init()
    node = rclpy.create_node('park_steps')
    latest = {}

    def on_joints(msg):
        if names[0] in msg.name:
            latest.update(zip(msg.name, msg.position))
    node.create_subscription(JointState, tgt['arm']['joint_states_topic'], on_joints,
                             qos_profile_sensor_data)
    deadline = time.monotonic() + 10.0
    while not all(n in latest for n in names) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not all(n in latest for n in names):
        print('no arm joint states: goal NOT sent')
        return 1
    continuous = [math.isinf(lo) for lo in URDF_LOWER]
    measured = [latest[n] for n in names]
    worst, ref = best_start(measured, [start] + ALT_STARTS.get((seq, step_name), []), continuous)
    errors = pose_errors_deg(measured, ref, continuous)
    if ref != start:
        print('start: the pose the arm settled into on the pad (between pre-park and park)')
    print('joint   measured  step start  goal   (deg)')
    for i, (m, s, g, e) in enumerate(zip(measured, ref, goal, errors)):
        print(f'  J{i + 1}   {m / DEG:8.1f}  {s:8.1f}  {g:8.1f}  (start error {e:+.1f})')
    if worst > START_TOLERANCE_DEG:
        print(f'arm is not at the start of step {seq} {step_name} '
              f'(> {START_TOLERANCE_DEG} deg): goal NOT sent')
        return 1
    print(f'\nStep {seq} {step_name}: MoveArm joint goal in {duration_s:.0f} s on {action} '
          f'(target {target}).')
    prompt = 'Operator reads it aloud, checker confirms, safety person ready. Type yes: '
    if input(prompt) != 'yes':
        print('goal NOT sent')
        return 1
    client = ActionClient(node, MoveArm, action)
    if not client.wait_for_server(timeout_sec=5.0):
        print(f'{action} not available: goal NOT sent')
        return 1
    msg = MoveArm.Goal(named_pose='', joint_positions=[float(v) for v in radians(goal)],
                       duration_s=float(duration_s))
    future = client.send_goal_async(msg)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if not handle.accepted:
        print('goal rejected')
        return 1
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    result = result_future.result().result
    print(f'success: {result.success}  reason: {result.reason!r}')
    p = result.end_effector_pose.pose.position
    if result.end_effector_pose.header.frame_id:
        print(f'end effector ({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) in '
              f'{result.end_effector_pose.header.frame_id}')
    # F1: the controller reports success at the end of the trajectory time even when the arm did
    # not arrive, so read the joints again and compare them with the goal.
    settle_end = time.monotonic() + SETTLE_S
    while time.monotonic() < settle_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    latest.clear()
    deadline = time.monotonic() + 5.0
    while not all(n in latest for n in names) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    rc = 0 if result.success else 1
    if not all(n in latest for n in names):
        print('no arm joint states after the move: arrival NOT confirmed. Stop the sequence.')
        rc = 1
    else:
        goal_errors = pose_errors_deg([latest[n] for n in names], goal, continuous)
        worst_goal = max(abs(e) for e in goal_errors)
        print('arrival check (deg): '
              + '  '.join(f'J{i + 1} {e:+.1f}' for i, e in enumerate(goal_errors)))
        if worst_goal > GOAL_TOLERANCE_DEG:
            print(f'NOT at the goal: largest joint error {worst_goal:.1f} deg > '
                  f'{GOAL_TOLERANCE_DEG} deg, whatever the success flag says (F1). Stop: do not '
                  'send the next step; check the Kinova LED (runbook section 9).')
            rc = 1
        else:
            print(f'arrived: every joint within {GOAL_TOLERANCE_DEG} deg of the goal')
    node.destroy_node()
    rclpy.shutdown()
    return rc


def main():
    """Parse the arguments and run --check or --send."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--check', action='store_true', help='offline check of all steps')
    parser.add_argument('--send', nargs=2, metavar=('SEQUENCE', 'STEP'),
                        help=f'send one step; sequences: {", ".join(SEQUENCES)}')
    parser.add_argument('--target', choices=['sim', 'real'], default='sim')
    parser.add_argument('--duration', type=float, default=MIN_DURATION_S,
                        help=f'seconds per step (>= {MIN_DURATION_S})')
    args = parser.parse_args()
    if args.check:
        return do_check(args.target)
    if args.send:
        seq, step = args.send
        if seq not in SEQUENCES:
            parser.error(f'unknown sequence {seq}; choose from {", ".join(SEQUENCES)}')
        return do_send(seq, step, args.target, args.duration)
    parser.print_help()
    return 2


if __name__ == '__main__':
    sys.exit(main())
