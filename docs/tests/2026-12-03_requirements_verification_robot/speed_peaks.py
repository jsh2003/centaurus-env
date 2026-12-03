#!/usr/bin/env python3
"""Base speed peaks per drive in the rosbags of the 3 Dec robot run (SR-3). Read only.

Usage (ROS 2 Jazzy sourced):
    python3 speed_peaks.py ~/centaurus-session-logs/verify_real_2026-12-03_1004/robot/{fr8_cancel,sr5_r7a,...}

A drive is a stretch of non-zero commands on platform/cmd_vel; it ends at a zero command or when the
command stream stops for more than 0.25 s (R7d kills base_interface, which then sends no zero).
Per bag it prints:
    cmd_max      highest commanded planar speed
    start max    highest raw odometry speed (platform/odom twist) in the first 1 s of each drive
    steady       raw odometry samples from 1 s after the start to the last non-zero command
    best 1-s     highest speed from the odometry pose over any window of at least 1 s
    start lag    time from the first non-zero command to raw odometry above 0.01 m/s
    stop lag     time from the first zero command to raw odometry below 0.09 m/s
"""
import math
import sys

from rclpy.serialization import deserialize_message

import rosbag2_py

from rosidl_runtime_py.utilities import get_message

NS = '/r100_0135'
CMD = f'{NS}/platform/cmd_vel'
ODOM = f'{NS}/platform/odom'
MOVING = 0.001  # m/s, a command above this counts as driving
GAP = 0.25      # s, a longer pause in the command stream ends a drive


def read(bag):
    """Return {topic: [(receive time s, planar speed m/s, (x, y) or None, header stamp s)]}."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[CMD, ODOM]))
    out = {CMD: [], ODOM: []}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        msg = deserialize_message(raw, get_message(types[topic]))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == ODOM:
            tw, pose = msg.twist.twist, (msg.pose.pose.position.x, msg.pose.pose.position.y)
        else:
            tw, pose = msg.twist, None
        out[topic].append((t_ns * 1e-9, math.hypot(tw.linear.x, tw.linear.y), pose, stamp))
    return out


def drives(cmd):
    """Return [(t_first_nonzero, t_last_nonzero)] of each drive longer than 0.5 s."""
    segs, start, last = [], None, None
    for t, v, _, _ in cmd:
        if start is not None and t - last > GAP:
            segs.append((start, last))
            start = None
        if v > MOVING:
            if start is None:
                start = t
            last = t
        elif start is not None:
            segs.append((start, last))
            start = None
    if start is not None:
        segs.append((start, last))
    return [s for s in segs if s[1] - s[0] > 0.5]


def best_1s(samples):
    """Highest pose-derived speed over any window of at least 1 s (header stamps)."""
    best = 0.0
    for i, (_, _, pa, sa) in enumerate(samples):
        for _, _, pb, sb in samples[i + 1:]:
            if sb - sa >= 1.0:
                best = max(best, math.hypot(pb[0] - pa[0], pb[1] - pa[1]) / (sb - sa))
                break
    return best


def first(samples, t0, cond):
    """Return the time after t0 of the first sample whose speed meets cond, or None."""
    return next((t - t0 for t, v, _, _ in samples if t >= t0 and cond(v)), None)


def summarise(bag):
    """Collect the per-drive values of one bag."""
    d = read(bag)
    cmd, odom = d[CMD], d[ODOM]
    r = {'drives': 0, 'cmd': [], 'starts': [], 'steady': [], 'best1': [], 'ls': [], 'lz': []}
    for a, b in drives(cmd):
        first_s = [v for t, v, _, _ in odom if a <= t < a + 1.0]
        if not first_s:
            continue
        r['drives'] += 1
        r['cmd'].append(max(v for t, v, _, _ in cmd if a <= t <= b))
        r['starts'].append(max(first_s))
        r['steady'] += [v for t, v, _, _ in odom if a + 1.0 <= t <= b]
        r['best1'].append(best_1s([s for s in odom if a + 1.0 <= s[0] <= b + 0.05]))
        r['ls'].append(first(odom, a, lambda v: v > 0.01))
        zero = next((t for t, v, _, _ in cmd if t > b and v <= MOVING), None)
        if zero is not None:
            r['lz'].append(first(odom, zero, lambda v: v < 0.09))
    r['ls'] = [x for x in r['ls'] if x is not None]
    r['lz'] = [x for x in r['lz'] if x is not None]
    return r


def line(name, r):
    """Format one summary line."""
    s = r['steady']
    return (f"{name:11s} drives {r['drives']:3d} cmd_max {max(r['cmd']):.4f} | "
            f"start max {min(r['starts']):.4f}-{max(r['starts']):.4f} | "
            f'steady n {len(s)} max {max(s):.4f} >0.102 {100 * sum(v > 0.102 for v in s) / len(s):.1f}% '
            f">0.105 {sum(v > 0.105 for v in s)} | best 1-s pose {max(r['best1']):.4f} | "
            f"start lag {min(r['ls']):.2f}-{max(r['ls']):.2f} s | stop lag {min(r['lz']):.2f}-{max(r['lz']):.2f} s")


if __name__ == '__main__':
    total = {'drives': 0, 'cmd': [], 'starts': [], 'steady': [], 'best1': [], 'ls': [], 'lz': []}
    for bag in sys.argv[1:]:
        r = summarise(bag)
        print(line(bag.rstrip('/').split('/')[-1], r))
        for k in total:
            total[k] += r[k]
    if len(sys.argv) > 2:
        print(line('ALL', total))
