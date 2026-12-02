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
SR-5 / SR-3 evidence from one CLOSED rosbag2 (MCAP), per trial (verify_requirements.py helper).

Owner role: SR-5 owner (Hof), 2 Dec 2026.

What it does:
    Reads the bag once and evaluates every trial window given on the command line:
      loss time  the last message of the cut source before its first gap after BASE_MOVE:
                   operator     /centaurus/operator_heartbeat (R7a: laptop link)
                   arm          arm joint states on the joint-state topic (R7b: Kinova link)
                   coordinator  /centaurus/heartbeat (R7c: task_server killed)
                   base         base_interface's own cmd_vel (R7d: base_interface killed)
                   arm_status   /centaurus/arm/status (Digital Twin R7b: arm_interface paused)
      stop       first raw and filtered odometry sample after the loss with |v| < STILL_MPS that
                 stays below it for STILL_HOLD_S (the lab procedure's definition)
      task       state sequence after the loss with messages and reset_required
      arm        largest arm joint change between the loss and the end of the window (no new arm
                 motion, SR-5) and whether ARM_REACH started after the loss
      speeds     peak commanded (platform cmd_vel) and measured (odometry) speed (SR-3)
    Prints one JSON document on stdout.

Called by: verify_requirements.py (over SSH on the robot, or locally for the Digital Twin).
Calls: rosbag2_py, rclpy serialization, the message types of the bag (source the workspace).

Units: seconds (unix time of the bag's receive stamps), m/s, degrees.

Deliberately NOT done here: no pass/fail decision (verify_requirements.py applies the limits),
    no ROS graph access, no writing.
"""

import argparse
import json
import math
import sys

STILL_MPS = 0.005
STILL_HOLD_S = 1.0
# A cut lasts seconds (8 s laptop block, driver stopped, node killed), while normal jitter is short
# (operator heartbeat pauses up to 0.75 s on 2 Dec): only a gap this long marks the loss.
GAP_S = {'operator': 1.0, 'arm': 0.5, 'arm_status': 1.0, 'coordinator': 1.0, 'base': 1.0}


def parse_args(argv):
    """Parse the command line (see --help)."""
    p = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    p.add_argument('bag')
    p.add_argument('--ns', required=True, help='robot namespace, e.g. /r100_0135 or /r100_0000')
    p.add_argument('--trial', action='append', default=[],
                   help='NAME:KIND:T0:T1, KIND operator|arm|arm_status|coordinator|base|none, '
                        'T0/T1 unix times')
    return p.parse_args(argv)


def read_bag(uri, ns):
    """Return {topic: [(t, msg)]} for the topics this helper needs."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = ['/centaurus/task_status', '/centaurus/operator_heartbeat', '/centaurus/heartbeat',
              '/centaurus/arm/status', '/centaurus/base/status', f'{ns}/platform/joint_states',
              f'{ns}/platform/odom', f'{ns}/platform/odom/filtered', f'{ns}/platform/cmd_vel',
              f'{ns}/centaurus/cmd_vel']
    present = [t for t in wanted if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    data = {t: [] for t in wanted}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        data[topic].append((stamp * 1e-9, deserialize_message(raw, get_message(types[topic]))))
    return data


def speed_of(msg):
    """Return the planar speed of an Odometry, Twist or TwistStamped message [m/s]."""
    if hasattr(msg, 'twist') and hasattr(msg.twist, 'twist'):
        t = msg.twist.twist
    elif hasattr(msg, 'twist'):
        t = msg.twist
    else:
        t = msg
    return math.hypot(t.linear.x, t.linear.y)


def arm_samples(data, ns):
    """Return [(t, positions)] of joint-state messages that carry arm joints (not wheels)."""
    out = []
    for t, m in data[f'{ns}/platform/joint_states']:
        if m.name and any('wheel' not in n for n in m.name):
            out.append((t, list(m.position)))
    return out


def loss_time(kind, data, ns, after, until):
    """Return the last message time of the cut source before its first gap after `after`."""
    if kind == 'operator':
        times = [t for t, _ in data['/centaurus/operator_heartbeat']]
    elif kind == 'coordinator':
        times = [t for t, _ in data['/centaurus/heartbeat']]
    elif kind == 'arm':
        times = [t for t, _ in arm_samples(data, ns)]
    elif kind == 'base':
        times = [t for t, _ in data[f'{ns}/centaurus/cmd_vel']]
    elif kind == 'arm_status':
        times = [t for t, _ in data['/centaurus/arm/status']]
    else:
        return None
    times = [t for t in times if t <= until]
    gap = GAP_S[kind]
    for a, b in zip(times, times[1:] + [math.inf]):
        if a >= after and b - a > gap:
            return a
    return None


def still_after(samples, t_loss, t_end):
    """Return the first sample time after t_loss from which |v| stays < STILL_MPS for the hold."""
    window = [(t, speed_of(m)) for t, m in samples if t_loss < t <= t_end + STILL_HOLD_S]
    for i, (t, v) in enumerate(window):
        if v >= STILL_MPS:
            continue
        held = [w for s, w in window[i:] if s <= t + STILL_HOLD_S]
        if all(w < STILL_MPS for w in held) and window[-1][0] >= t + STILL_HOLD_S * 0.9:
            return t
    return None


def evaluate(name, kind, t0, t1, data, ns):
    """Return the evidence dict of one trial window [t0, t1]."""
    states = [(t, m) for t, m in data['/centaurus/task_status'] if t0 <= t <= t1]
    base_move = next((t for t, m in states if m.state == 'BASE_MOVE'), None)
    out = {'name': name, 'kind': kind, 't0': t0, 't1': t1, 'base_move_t': base_move}
    transitions = []
    for t, m in states:
        if not transitions or transitions[-1][1:] != (m.state, m.message, m.reset_required):
            transitions.append((t, m.state, m.message, m.reset_required))
    out['transitions'] = [{'t': t, 'state': s, 'message': msg[:160], 'reset_required': r}
                          for t, s, msg, r in transitions]
    cmd = [(t, speed_of(m)) for t, m in data[f'{ns}/platform/cmd_vel'] if t0 <= t <= t1]
    odom = [(t, speed_of(m)) for t, m in data[f'{ns}/platform/odom'] if t0 <= t <= t1]
    filt = [(t, speed_of(m)) for t, m in data[f'{ns}/platform/odom/filtered'] if t0 <= t <= t1]
    out['peak_cmd_mps'] = max((v for _, v in cmd), default=None)
    out['peak_odom_mps'] = max((v for _, v in odom), default=None)
    out['peak_filtered_mps'] = max((v for _, v in filt), default=None)
    moving = ('VALIDATE', 'ARM_TRANSPORT', 'BASE_MOVE', 'ARM_REACH')
    gaps = [b[0] - a[0] for a, b in zip(states, states[1:]) if a[1].state in moving]
    out['task_status_max_gap_moving_s'] = round(max(gaps), 3) if gaps else None
    if kind == 'none' or base_move is None:
        return out
    t_loss = loss_time(kind, data, ns, base_move, t1)
    out['loss_t'] = t_loss
    if t_loss is None:
        return out
    rel = (lambda t: None if t is None else round(t - t_loss, 3))
    out['v_at_loss_mps'] = max((v for t, v in odom if t_loss - 0.5 <= t <= t_loss), default=None)
    zero = next((t for t, v in cmd if t > t_loss and v < 1e-4), None)
    out['first_zero_cmd_s'] = rel(zero)
    out['still_raw_s'] = rel(still_after(data[f'{ns}/platform/odom'], t_loss, t1))
    out['still_filtered_s'] = rel(still_after(data[f'{ns}/platform/odom/filtered'], t_loss, t1))
    after = [tr for tr in transitions if tr[0] > t_loss]
    out['states_after_loss'] = [{'t_rel': rel(t), 'state': s, 'message': msg[:160],
                                 'reset_required': r} for t, s, msg, r in after]
    out['arm_reach_after_loss'] = any(s == 'ARM_REACH' for _, s, _, _ in after)
    last = transitions[-1] if transitions else None
    out['final_state'] = last[1] if last else None
    out['final_reset_required'] = last[3] if last else None
    out['stop_with_reset'] = any(s == 'STOP' and r for _, s, _, r in after)
    bases = [(t, m) for t, m in data['/centaurus/base/status'] if t_loss <= t <= t1]
    out['base_watchdog_tripped'] = any(m.watchdog_tripped for _, m in bases)
    arm = [(t, q) for t, q in arm_samples(data, ns) if t0 <= t <= t1]
    before = [q for t, q in arm if t <= t_loss]
    later = [q for t, q in arm if t > t_loss]
    if before and later:
        ref = before[-1]
        out['arm_max_change_deg'] = round(max(
            abs(math.degrees(math.atan2(math.sin(a - b), math.cos(a - b))))
            for q in later for a, b in zip(q, ref)), 2)
    else:
        out['arm_max_change_deg'] = None
    return out


def main(argv=None):
    """Read the bag and print the evidence of every --trial as JSON."""
    args = parse_args(sys.argv[1:] if argv is None else argv)
    data = read_bag(args.bag, args.ns)
    trials = []
    for spec in args.trial:
        name, kind, t0, t1 = spec.split(':')
        trials.append(evaluate(name, kind, float(t0), float(t1), data, args.ns))
    gaps = []
    hb = [t for t, _ in data['/centaurus/operator_heartbeat']]
    for a, b in zip(hb, hb[1:]):
        gaps.append(b - a)
    print(json.dumps({'bag': args.bag, 'trials': trials,
                      'operator_heartbeat_max_gap_s': round(max(gaps), 3) if gaps else None,
                      'operator_heartbeat_gaps_over_0_4_s': sum(1 for g in gaps if g > 0.4)}))


if __name__ == '__main__':
    main()
