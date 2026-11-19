#!/usr/bin/env python3
"""Link stability measurement for T4.2.e (CENTAURUS, Autumn 2026), v1.0 19 Nov 2026.

T4.2.e: "Test the stability of the connection to both robots" (Ridgeback R100-0135 and
Kinova Gen3, arm on the Ridgeback network since 19 Nov, ADR-008 Route B).

Lab tool (scripts/lab/), not part of the coordination software, not run by CI.

What it does - and what it never does:
  - It SUBSCRIBES to robot topics with best-effort QoS (matches reliable and best-effort
    publishers) and records the arrival time of every message. At the end it reports the
    gaps between messages against the timeouts of our software (see THRESHOLDS below).
  - Optionally it measures the ROS 2 round trip over the Wi-Fi: on the VM `--probe-rate`
    publishes a sequence number (std_msgs/msg/UInt64), on the robot `--echo` sends it back.
    Probe and echo topics must be under /centaurus_test/ (refused otherwise). Nothing
    subscribes to them except this tool.
  - It NEVER publishes on a robot topic and never moves anything. A run always has a time
    limit (SAFETY.md 6.2: no open-ended publishers on the robot network).

Thresholds reported by default (proposals in centaurus_bringup/config/common.yaml, 19 Nov):
  0.1 s  wheel controller reference_timeout (base commands, Test #4)
  0.3 s  arm.joint_state_timeout_s (Kinova link check, SR-5)
  0.5 s  task.operator_heartbeat_timeout_s, base.odom_timeout_s, base.heartbeat_timeout_s
  1.0 s  SR-5 stop budget

Arrival times are taken with time.monotonic() when the callback runs, so a busy computer
shows up as a gap too. Monotonic times of two computers cannot be compared; wall-clock
times in the CSV files are only for correlating events (clocks are not synchronised).

Usage (both at the same time; start the robot side first):
  robot:  python3 link_stability.py --label robot --duration 1920 --echo \\
            --topic arm /r100_0135/platform/joint_states sensor_msgs/msg/JointState \\
            --require-joint arm arm_0_joint_1 \\
            --topic wifi /r100_0135/platform/wifi_connected std_msgs/msg/Bool
  VM:     python3 link_stability.py --label vm --duration 1800 --probe-rate 10 \\
            --topic odom /r100_0135/platform/odom/filtered nav_msgs/msg/Odometry \\
            --topic arm /r100_0135/platform/joint_states sensor_msgs/msg/JointState \\
            --require-joint arm arm_0_joint_1

Output (directory --out): summary.md, summary.json, gaps.csv, minutes.csv, and rtt.csv
(probe) / probe_in.csv (echo). Ctrl+C ends the run early and still writes the files.
"""
import argparse
import bisect
import csv
import datetime
import json
import math
import os
import re
import socket
import sys
import time

VERSION = 'link_stability.py 1.0 (19 Nov 2026)'
TEST_TOPIC_PREFIX = '/centaurus_test/'
DEFAULT_PROBE_TOPIC = '/centaurus_test/link_probe'
DEFAULT_ECHO_TOPIC = '/centaurus_test/link_probe_echo'
DEFAULT_THRESHOLDS = (0.1, 0.3, 0.5, 1.0)
RTT_THRESHOLDS = (0.05, 0.1, 0.3, 0.5)
MAX_DURATION_S = 4 * 3600.0
MAX_PROBE_RATE_HZ = 50.0
PROBE_GRACE_S = 2.0
RESERVED_LABELS = ('probe_in', 'probe_echo')
JOINT_STATE_TYPE = 'sensor_msgs/msg/JointState'
BOOL_TYPE = 'std_msgs/msg/Bool'
LABEL_RE = re.compile(r'^[a-z][a-z0-9_]{0,31}$')


# ---------------------------------------------------------------------------
# Pure logic (no ROS imports): statistics and argument checks. Tested in
# test_link_stability.py without ROS.
# ---------------------------------------------------------------------------
def percentile(values, p):
    """Return the nearest-rank percentile p (0-100) of values, or None if empty."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, math.ceil(p / 100.0 * len(ordered)))
    return ordered[min(rank, len(ordered)) - 1]


def longest_missing_run(received, lo, hi):
    """Return (length, first_missing) of the longest run of integers in [lo, hi] not in received."""
    best_len, best_start = 0, None
    run_len, run_start = 0, None
    have = set(received)
    for n in range(lo, hi + 1):
        if n in have:
            run_len, run_start = 0, None
            continue
        if run_len == 0:
            run_start = n
        run_len += 1
        if run_len > best_len:
            best_len, best_start = run_len, run_start
    return best_len, best_start


class GapStats:
    """Arrival times of one topic and the gaps between them."""

    def __init__(self, label, thresholds=DEFAULT_THRESHOLDS):
        self.label = label
        self.thresholds = tuple(sorted(thresholds))
        self.arrivals = []

    def add(self, t):
        self.arrivals.append(t)

    def gaps(self):
        a = self.arrivals
        return [a[i + 1] - a[i] for i in range(len(a) - 1)]

    def window(self, t_from, t_to):
        """Return (count, max_gap) for arrivals in (t_from, t_to].

        The gap from the last arrival before the window to the first one inside it counts,
        and so does the open silence from the last arrival to t_to.
        """
        a = self.arrivals
        i = bisect.bisect_right(a, t_from)
        j = bisect.bisect_right(a, t_to)
        inside = a[i:j]
        prev = a[i - 1] if i > 0 else None
        max_gap = 0.0
        last = prev
        for t in inside:
            if last is not None:
                max_gap = max(max_gap, t - last)
            last = t
        if last is not None:
            max_gap = max(max_gap, t_to - last)
        return len(inside), (max_gap if last is not None else None)

    def events(self, end):
        """Gaps above the lowest threshold: list of (start, stop, gap_s, open_flag)."""
        if not self.thresholds:
            return []
        limit = self.thresholds[0]
        a = self.arrivals
        out = [(a[i], a[i + 1], a[i + 1] - a[i], False)
               for i in range(len(a) - 1) if a[i + 1] - a[i] > limit]
        if a and end - a[-1] > limit:
            out.append((a[-1], end, end - a[-1], True))
        return out

    def minute_table(self, start, end, bucket_s=60.0):
        """Per bucket: (index, count, max_gap ending in the bucket). Empty buckets included."""
        n_buckets = max(1, int(math.ceil((end - start) / bucket_s)))
        counts = [0] * n_buckets
        max_gaps = [0.0] * n_buckets
        prev = None
        for t in self.arrivals:
            k = min(n_buckets - 1, max(0, int((t - start) // bucket_s)))
            counts[k] += 1
            if prev is not None:
                max_gaps[k] = max(max_gaps[k], t - prev)
            prev = t
        return [(k, counts[k], max_gaps[k]) for k in range(n_buckets)]

    def summary(self, start, end):
        a = self.arrivals
        gaps = self.gaps()
        trailing = (end - a[-1]) if a else (end - start)
        all_gaps = gaps + [trailing]  # no message at all = one silence over the whole run
        s = {
            'label': self.label,
            'messages': len(a),
            'first_after_s': (a[0] - start) if a else None,
            'rate_hz': ((len(a) - 1) / (a[-1] - a[0])) if len(a) >= 2 and a[-1] > a[0] else None,
            'gap_median_s': percentile(gaps, 50),
            'gap_p99_s': percentile(gaps, 99),
            'gap_p999_s': percentile(gaps, 99.9),
            'gap_max_s': max(all_gaps) if all_gaps else None,
            'gap_max_at_s': None,
            'silence_at_end_s': trailing,
            'gaps_above': {},
        }
        k = all_gaps.index(max(all_gaps))
        if not a:
            s['gap_max_at_s'] = 0.0
        else:
            s['gap_max_at_s'] = (a[k] if k < len(gaps) else a[-1]) - start
        for th in self.thresholds:
            s['gaps_above'][f'{th:g}'] = sum(1 for g in all_gaps if g > th)
        return s


class BoolTrack:
    """Value changes of a std_msgs/Bool topic (e.g. platform/wifi_connected)."""

    def __init__(self):
        self.changes = []  # (t, value)

    def observe(self, t, value):
        if not self.changes or self.changes[-1][1] != value:
            self.changes.append((t, value))

    def summary(self, start, end):
        if not self.changes:
            return {'initial': None, 'changes': 0, 'false_total_s': None}
        false_total = 0.0
        for i, (t, v) in enumerate(self.changes):
            t_next = self.changes[i + 1][0] if i + 1 < len(self.changes) else end
            if v is False:
                false_total += t_next - t
        return {'initial': self.changes[0][1], 'changes': len(self.changes) - 1,
                'false_total_s': false_total,
                'change_times_s': [round(t - start, 3) for t, _ in self.changes[1:]]}


class ProbeStats:
    """VM side: probe sequence numbers sent and their echoes (ROS 2 round trip)."""

    def __init__(self):
        self.sent = {}       # seq -> monotonic send time
        self.sent_wall = {}  # seq -> wall time
        self.rtt = {}        # seq -> round trip [s]
        self.unexpected = 0  # duplicates or unknown seq

    def on_send(self, seq, t, wall):
        self.sent[seq] = t
        self.sent_wall[seq] = wall

    def on_echo(self, seq, t):
        if seq in self.sent and seq not in self.rtt:
            self.rtt[seq] = t - self.sent[seq]
        else:
            self.unexpected += 1

    def window(self, t_from, t_to):
        """RTTs of probes sent in (t_from, t_to] and how many of them have no echo yet."""
        rtts, missing = [], 0
        for seq, t in self.sent.items():
            if t_from < t <= t_to:
                if seq in self.rtt:
                    rtts.append(self.rtt[seq])
                else:
                    missing += 1
        return rtts, missing

    def summary(self):
        n_sent = len(self.sent)
        rtts = list(self.rtt.values())
        lost = [s for s in self.sent if s not in self.rtt]
        run_len, run_start = (longest_missing_run(self.rtt.keys(), min(self.sent), max(self.sent))
                              if self.sent else (0, None))
        ms = [r * 1000.0 for r in rtts]
        return {
            'sent': n_sent,
            'echoed': len(rtts),
            'lost': len(lost),
            'loss_pct': (100.0 * len(lost) / n_sent) if n_sent else None,
            'unexpected': self.unexpected,
            'rtt_min_ms': min(ms) if ms else None,
            'rtt_median_ms': percentile(ms, 50),
            'rtt_mean_ms': (sum(ms) / len(ms)) if ms else None,
            'rtt_p95_ms': percentile(ms, 95),
            'rtt_p99_ms': percentile(ms, 99),
            'rtt_max_ms': max(ms) if ms else None,
            'rtt_above': {f'{th:g}': sum(1 for r in rtts if r > th) for th in RTT_THRESHOLDS},
            'longest_lost_run': run_len,
            'longest_lost_run_first_seq': run_start,
        }


class SeqStats:
    """Robot side: probe sequence numbers received (VM -> robot direction)."""

    def __init__(self):
        self.received = []

    def add(self, seq):
        self.received.append(seq)

    def summary(self):
        if not self.received:
            return {'received': 0, 'unique': 0, 'expected': None, 'missing': None,
                    'duplicates': 0, 'longest_missing_run': None}
        unique = set(self.received)
        lo, hi = min(unique), max(unique)
        expected = hi - lo + 1
        run_len, run_start = longest_missing_run(unique, lo, hi)
        return {'received': len(self.received), 'unique': len(unique), 'first_seq': lo,
                'last_seq': hi, 'expected': expected, 'missing': expected - len(unique),
                'missing_pct': 100.0 * (expected - len(unique)) / expected,
                'duplicates': len(self.received) - len(unique),
                'longest_missing_run': run_len, 'longest_missing_run_first_seq': run_start}


def parse_thresholds(text):
    values = []
    for part in text.split(','):
        part = part.strip()
        if part:
            values.append(float(part))
    return tuple(sorted(values))


def validate_args(args):
    """Return a list of reasons to refuse the run (empty list = OK). Never adjusts values."""
    problems = []
    if not (isinstance(args.duration, (int, float)) and 0.0 < args.duration <= MAX_DURATION_S):
        problems.append(f'--duration {args.duration!r} must be in (0, {MAX_DURATION_S:.0f}] s: '
                        'a run always has a time limit (SAFETY.md 6.2, no open-ended publishers)')
    if not LABEL_RE.match(args.label or ''):
        problems.append(f'--label {args.label!r}: use lower case letters, digits, _ (max 32)')
    if args.probe_rate and args.echo:
        problems.append('--probe-rate and --echo exclude each other: probe on the VM, echo on the robot')
    if args.probe_rate is not None and args.probe_rate != 0 and \
            not 0.0 < args.probe_rate <= MAX_PROBE_RATE_HZ:
        problems.append(f'--probe-rate {args.probe_rate!r} must be in (0, {MAX_PROBE_RATE_HZ:g}] Hz')
    for name, value in (('--probe-topic', args.probe_topic), ('--echo-topic', args.echo_topic)):
        if not value.startswith(TEST_TOPIC_PREFIX) or len(value) <= len(TEST_TOPIC_PREFIX):
            problems.append(f'{name} {value!r} refused: this tool publishes only under '
                            f'{TEST_TOPIC_PREFIX} (never on a robot topic)')
    if args.probe_topic == args.echo_topic:
        problems.append('--probe-topic and --echo-topic must differ')
    labels = [t[0] for t in args.topic]
    for label, name, type_str in args.topic:
        if not LABEL_RE.match(label):
            problems.append(f'topic label {label!r}: use lower case letters, digits, _ (max 32)')
        if label in RESERVED_LABELS:
            problems.append(f'topic label {label!r} is reserved')
        if not name.startswith('/'):
            problems.append(f'topic {name!r} must be an absolute name (starts with /)')
        if type_str.count('/') != 2:
            problems.append(f'type {type_str!r} must look like pkg/msg/Type')
    dup = sorted({x for x in labels if labels.count(x) > 1})
    if dup:
        problems.append(f'duplicate topic labels: {dup}')
    types = {t[0]: t[2] for t in args.topic}
    for label, joint in args.require_joint:
        if label not in types:
            problems.append(f'--require-joint {label!r}: no --topic with that label')
        elif types[label] != JOINT_STATE_TYPE:
            problems.append(f'--require-joint {label!r}: topic type is {types[label]}, '
                            f'needs {JOINT_STATE_TYPE}')
    if not args.topic and not args.probe_rate and not args.echo:
        problems.append('nothing to measure: give --topic, --probe-rate or --echo')
    try:
        th = parse_thresholds(args.thresholds)
        if not th or any(x <= 0 for x in th):
            problems.append('--thresholds must be positive seconds, e.g. 0.1,0.3,0.5,1.0')
    except ValueError:
        problems.append(f'--thresholds {args.thresholds!r} is not a comma-separated list of numbers')
    return problems


def build_parser():
    p = argparse.ArgumentParser(
        description='T4.2.e link stability: message gaps on robot topics and ROS 2 round trip '
                    '(read-only on robot topics).')
    p.add_argument('--label', required=True, help='name of this computer in the outputs, e.g. vm, robot')
    p.add_argument('--duration', type=float, required=True, help='run time [s], at most 4 h')
    p.add_argument('--out', default=None, help='output directory (default ./t42e_<label>_<time>)')
    p.add_argument('--topic', nargs=3, action='append', default=[], metavar=('LABEL', 'NAME', 'TYPE'),
                   help='topic to monitor, e.g. odom /r100_0135/platform/odom/filtered nav_msgs/msg/Odometry')
    p.add_argument('--require-joint', nargs=2, action='append', default=[], metavar=('LABEL', 'JOINT'),
                   help='count only JointState messages that contain JOINT (arm and wheels share one topic)')
    p.add_argument('--probe-rate', type=float, default=0.0,
                   help='VM: publish a probe at this rate [Hz] and measure the round trip (0 = off)')
    p.add_argument('--echo', action='store_true', help='robot: send every probe back on the echo topic')
    p.add_argument('--probe-topic', default=DEFAULT_PROBE_TOPIC)
    p.add_argument('--echo-topic', default=DEFAULT_ECHO_TOPIC)
    p.add_argument('--thresholds', default=','.join(f'{x:g}' for x in DEFAULT_THRESHOLDS),
                   help='gap thresholds [s], comma-separated')
    p.add_argument('--report-every', type=float, default=10.0, help='console report period [s]')
    return p


# ---------------------------------------------------------------------------
# Output
# ---------------------------------------------------------------------------
def _fmt(value, digits=3):
    if value is None:
        return '-'
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def write_outputs(out_dir, meta, gap_stats, bool_tracks, probe, seq, start, end, wall0, mono0):
    os.makedirs(out_dir, exist_ok=True)

    def wall(t):
        return datetime.datetime.fromtimestamp(wall0 + (t - mono0)).isoformat(timespec='milliseconds')

    result = {'meta': meta, 'topics': {}, 'bools': {}, 'probe': None, 'probe_in': None}

    # Topic statistics end at `end`; arrivals in the probe grace period only count for the RTT.
    for gs in gap_stats.values():
        gs.arrivals = [t for t in gs.arrivals if t <= end]

    def end_for(label, gs):
        # The VM stops probing before the robot run ends: no open silence for probe_in.
        if label == 'probe_in' and gs.arrivals:
            return gs.arrivals[-1]
        return end

    for label, gs in gap_stats.items():
        result['topics'][label] = gs.summary(start, end_for(label, gs))
    for label, bt in bool_tracks.items():
        result['bools'][label] = bt.summary(start, end)
    if probe is not None:
        result['probe'] = probe.summary()
    if seq is not None:
        result['probe_in'] = seq.summary()

    with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
        json.dump(result, f, indent=2)

    with open(os.path.join(out_dir, 'gaps.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['label', 'gap_start_wall', 'gap_end_wall', 'gap_start_s', 'gap_s', 'open_at_end'])
        for label, gs in gap_stats.items():
            for t0, t1, g, is_open in gs.events(end_for(label, gs)):
                w.writerow([label, wall(t0), wall(t1), f'{t0 - start:.3f}', f'{g:.4f}', int(is_open)])

    with open(os.path.join(out_dir, 'minutes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['label', 'minute', 'messages', 'max_gap_s'])
        for label, gs in gap_stats.items():
            for k, n, g in gs.minute_table(start, end):
                w.writerow([label, k, n, f'{g:.4f}'])

    if probe is not None:
        with open(os.path.join(out_dir, 'rtt.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['seq', 'send_wall', 'send_s', 'rtt_ms'])
            for s in sorted(probe.sent):
                r = probe.rtt.get(s)
                w.writerow([s, datetime.datetime.fromtimestamp(probe.sent_wall[s]).isoformat(
                    timespec='milliseconds'), f'{probe.sent[s] - start:.3f}',
                    '' if r is None else f'{r * 1000.0:.3f}'])

    if seq is not None:
        with open(os.path.join(out_dir, 'probe_in.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['index', 'seq'])
            for i, s in enumerate(seq.received):
                w.writerow([i, s])

    lines = [f'# T4.2.e link stability – {meta["label"]} ({meta["host"]})', '',
             f'- Tool: {meta["version"]}',
             f'- Start: {meta["start_wall"]}; planned {meta["duration_s"]:.0f} s; '
             f'measured {meta["measured_s"]:.1f} s; interrupted: {meta["interrupted"]}',
             f'- ROS: RMW_IMPLEMENTATION={meta["env"]["RMW_IMPLEMENTATION"]}, '
             f'ROS_DOMAIN_ID={meta["env"]["ROS_DOMAIN_ID"]}, '
             f'ROS_AUTOMATIC_DISCOVERY_RANGE={meta["env"]["ROS_AUTOMATIC_DISCOVERY_RANGE"]}',
             f'- Command: `{meta["command"]}`', '']
    th = [f'{x:g}' for x in meta['thresholds_s']]
    if result['topics']:
        lines += ['## Message gaps (subscription: best effort)', '',
                  '| Topic | Messages | Rate [Hz] | First after [s] | Gap median [s] | p99 [s] | '
                  'p99.9 [s] | Max [s] | Max at [s] | ' + ' | '.join(f'> {x} s' for x in th) + ' |',
                  '|' + '---|' * (9 + len(th))]
        for label, s in result['topics'].items():
            lines.append(f'| {label} | {s["messages"]} | {_fmt(s["rate_hz"], 2)} | '
                         f'{_fmt(s["first_after_s"], 2)} | {_fmt(s["gap_median_s"], 4)} | '
                         f'{_fmt(s["gap_p99_s"], 4)} | {_fmt(s["gap_p999_s"], 4)} | '
                         f'{_fmt(s["gap_max_s"], 4)} | {_fmt(s["gap_max_at_s"], 1)} | '
                         + ' | '.join(str(s['gaps_above'][x]) for x in th) + ' |')
        lines += ['', 'Topics: ' + '; '.join(f'{lb} = `{nm}` ({tp})' + (
            f', only messages with `{meta["require_joint"][lb]}`' if lb in meta['require_joint'] else '')
            for lb, nm, tp in meta['topics']), '']
    for label, b in result['bools'].items():
        lines += [f'- `{label}` (Bool): initial {b["initial"]}, changes {b["changes"]}, '
                  f'false for {_fmt(b["false_total_s"], 2)} s'
                  + (f', changes at {b.get("change_times_s")} s' if b['changes'] else '')]
    if result['bools']:
        lines.append('')
    if result['probe'] is not None:
        p = result['probe']
        lines += ['## ROS 2 round trip (probe VM -> robot -> VM, best effort)', '',
                  f'- Rate {meta["probe_rate_hz"]:g} Hz on `{meta["probe_topic"]}`, echo on '
                  f'`{meta["echo_topic"]}`',
                  f'- Sent {p["sent"]}, echoed {p["echoed"]}, lost {p["lost"]} '
                  f'({_fmt(p["loss_pct"], 2)} %), longest lost run {p["longest_lost_run"]} probes '
                  f'(from seq {p["longest_lost_run_first_seq"]}), unexpected {p["unexpected"]}',
                  f'- RTT [ms]: min {_fmt(p["rtt_min_ms"], 2)}, median {_fmt(p["rtt_median_ms"], 2)}, '
                  f'mean {_fmt(p["rtt_mean_ms"], 2)}, p95 {_fmt(p["rtt_p95_ms"], 2)}, '
                  f'p99 {_fmt(p["rtt_p99_ms"], 2)}, max {_fmt(p["rtt_max_ms"], 2)}',
                  '- RTT above: ' + ', '.join(f'{k} s: {v}' for k, v in p['rtt_above'].items()), '']
    if result['probe_in'] is not None:
        q = result['probe_in']
        lines += ['## Probes received from the VM (VM -> robot)', '',
                  f'- Received {q["received"]} (unique {q["unique"]}), expected {q["expected"]}, '
                  f'missing {q["missing"]} ({_fmt(q.get("missing_pct"), 2)} %), duplicates '
                  f'{q["duplicates"]}, longest missing run {q["longest_missing_run"]}', '']
    if result['probe'] is not None or result['probe_in'] is not None:
        lines += ['Probe topics run at the probe rate: gaps of one period (0.1 s at 10 Hz) are nominal, '
                  'so their "> 0.1 s" column is not a finding; read 0.3 / 0.5 / 1.0 s.', '']
    lines += ['Thresholds: 0.1 s wheel controller reference_timeout; 0.3 s arm.joint_state_timeout_s; '
              '0.5 s operator heartbeat / odometry / heartbeat timeouts; 1.0 s SR-5 stop budget '
              '(common.yaml proposals, 19 Nov). Times "at" are seconds after the start of this run.', '']
    with open(os.path.join(out_dir, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines))
    return result, '\n'.join(lines)


# ---------------------------------------------------------------------------
# ROS part
# ---------------------------------------------------------------------------
def run(args):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from std_msgs.msg import UInt64

    thresholds = parse_thresholds(args.thresholds)
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=50)

    msg_types = {}
    for label, name, type_str in args.topic:
        try:
            msg_types[label] = get_message(type_str)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            print(f'REFUSED: unknown message type {type_str!r} for {label}: {exc}', file=sys.stderr)
            return 2

    rclpy.init()
    node = rclpy.create_node(f'link_stability_{args.label}')
    required = {label: joint for label, joint in args.require_joint}
    gap_stats = {label: GapStats(label, thresholds) for label, _, _ in args.topic}
    bool_tracks = {label: BoolTrack() for label, _, t in args.topic if t == BOOL_TYPE}
    probe = ProbeStats() if args.probe_rate else None
    seq = SeqStats() if args.echo else None
    if args.echo:
        gap_stats['probe_in'] = GapStats('probe_in', thresholds)
    if args.probe_rate:
        gap_stats['probe_echo'] = GapStats('probe_echo', thresholds)

    def make_cb(label):
        joint = required.get(label)
        stats = gap_stats[label]
        track = bool_tracks.get(label)

        def cb(msg):
            t = time.monotonic()
            if joint is not None and joint not in msg.name:
                return
            stats.add(t)
            if track is not None:
                track.observe(t, bool(msg.data))
        return cb

    subs = [node.create_subscription(msg_types[label], name, make_cb(label), qos)
            for label, name, _ in args.topic]

    mono0, wall0 = time.monotonic(), time.time()
    start = mono0
    stop_sending = start + args.duration
    end_planned = stop_sending + (PROBE_GRACE_S if args.probe_rate else 0.0)

    if args.echo:
        echo_pub = node.create_publisher(UInt64, args.echo_topic, qos)

        def on_probe(msg):
            t = time.monotonic()
            gap_stats['probe_in'].add(t)
            seq.add(int(msg.data))
            if t < stop_sending:
                echo_pub.publish(msg)
        subs.append(node.create_subscription(UInt64, args.probe_topic, on_probe, qos))

    if args.probe_rate:
        probe_pub = node.create_publisher(UInt64, args.probe_topic, qos)
        state = {'seq': 0}

        def on_echo(msg):
            t = time.monotonic()
            gap_stats['probe_echo'].add(t)
            probe.on_echo(int(msg.data), t)
        subs.append(node.create_subscription(UInt64, args.echo_topic, on_echo, qos))

        def send_probe():
            t = time.monotonic()
            if t >= stop_sending:
                timer.cancel()
                return
            state['seq'] += 1
            m = UInt64()
            m.data = state['seq']
            probe.on_send(state['seq'], t, time.time())
            probe_pub.publish(m)
        timer = node.create_timer(1.0 / args.probe_rate, send_probe)

    print(f'{VERSION}: label={args.label}, {args.duration:.0f} s, output {args.out}. Ctrl+C ends early.',
          flush=True)
    next_report = start + args.report_every
    last_report = start
    try:
        while rclpy.ok():
            now = time.monotonic()
            if now >= end_planned:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_report and now < stop_sending:
                parts = []
                for label, gs in gap_stats.items():
                    n, g = gs.window(last_report, now)
                    rate = n / (now - last_report)
                    parts.append(f'{label} {rate:.1f} Hz max gap {_fmt(g, 3)} s')
                if probe is not None:
                    rtts, missing = probe.window(last_report - 1.0, now - 1.0)
                    if rtts:
                        parts.append(f'rtt med {percentile(rtts, 50) * 1000:.1f} ms max '
                                     f'{max(rtts) * 1000:.1f} ms, no echo {missing}')
                    else:
                        parts.append(f'rtt -, no echo {missing}')
                print(f'[{now - start:7.0f} s] ' + ' | '.join(parts), flush=True)
                last_report = now
                next_report += args.report_every
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    interrupted = time.monotonic() < end_planned
    end = min(time.monotonic(), stop_sending)

    meta = {
        'version': VERSION, 'label': args.label, 'host': socket.gethostname(),
        'start_wall': datetime.datetime.fromtimestamp(wall0).isoformat(timespec='seconds'),
        'duration_s': args.duration, 'measured_s': end - start, 'interrupted': interrupted,
        'thresholds_s': list(thresholds), 'topics': [list(t) for t in args.topic],
        'require_joint': required, 'probe_rate_hz': args.probe_rate, 'echo': args.echo,
        'probe_topic': args.probe_topic, 'echo_topic': args.echo_topic,
        'command': ' '.join(sys.argv),
        'env': {k: os.environ.get(k, '(unset)') for k in
                ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')},
    }
    _, text = write_outputs(args.out, meta, gap_stats, bool_tracks, probe, seq, start, end, wall0, mono0)
    print('\n' + text, flush=True)
    print(f'Files written to {os.path.abspath(args.out)}', flush=True)
    try:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:  # context already shut down by Ctrl+C
        pass
    return 0


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    problems = validate_args(args)
    if problems:
        for p in problems:
            print(f'REFUSED: {p}', file=sys.stderr)
        return 2
    if args.out is None:
        args.out = f't42e_{args.label}_{datetime.datetime.now():%Y%m%d_%H%M%S}'
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
