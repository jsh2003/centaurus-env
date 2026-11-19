#!/usr/bin/env python3
"""Summarise a `ping -D -O` log for T4.2.e (CENTAURUS, Autumn 2026), v1.0 19 Nov 2026.

Lab tool (scripts/lab/), standard library only. Reads a log written with
    ping -D -O -i 0.2 -w 1800 <host> | tee <log>
and reports packet loss, RTT percentiles, RTTs above thresholds and the longest run of
missing replies (= longest outage). Test 4.2 used the plain ping summary; this adds the
distribution and the outages, which a 30 min stability run needs.

Usage:
  python3 ping_stats.py <log> [--interval 0.2] [--label "VM -> robot (Wi-Fi)"] [--json]
"""
import argparse
import json
import math
import re
import sys

REPLY_RE = re.compile(r'^\[(\d+\.\d+)\]\s+\d+ bytes from [^:]+: icmp_seq=(\d+) .*?time=([\d.]+) ms(.*)$')
NO_ANSWER_RE = re.compile(r'^\[(\d+\.\d+)\]\s+no answer yet for icmp_seq=(\d+)')
ERROR_RE = re.compile(r'^\[(\d+\.\d+)\]\s+From \S+ icmp_seq=(\d+) (.+)$')
TOTAL_RE = re.compile(r'^(\d+) packets transmitted, (\d+) received')
RTT_THRESHOLDS_MS = (10.0, 50.0, 100.0, 500.0)


def percentile(values, p):
    """Nearest-rank percentile p (0-100), or None if empty."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, math.ceil(p / 100.0 * len(ordered)))
    return ordered[min(rank, len(ordered)) - 1]


def parse(lines):
    replies = {}     # seq -> (timestamp, rtt_ms)
    duplicates = 0
    no_answer = set()
    errors = []
    transmitted = None
    for line in lines:
        line = line.rstrip('\n')
        m = REPLY_RE.match(line)
        if m:
            ts, seq, rtt, rest = float(m.group(1)), int(m.group(2)), float(m.group(3)), m.group(4)
            if 'DUP!' in rest or seq in replies:
                duplicates += 1
            else:
                replies[seq] = (ts, rtt)
            continue
        m = NO_ANSWER_RE.match(line)
        if m:
            no_answer.add(int(m.group(2)))
            continue
        m = ERROR_RE.match(line)
        if m:
            errors.append((float(m.group(1)), int(m.group(2)), m.group(3)))
            continue
        m = TOTAL_RE.match(line)
        if m:
            transmitted = int(m.group(1))
    return replies, duplicates, no_answer, errors, transmitted


def summarise(lines, interval=0.2):
    replies, duplicates, no_answer, errors, transmitted = parse(lines)
    seen = set(replies) | no_answer | {e[1] for e in errors}
    if transmitted is None:  # log cut before the summary line (e.g. Ctrl+C lost)
        transmitted = max(seen) if seen else 0
    expected = range(1, transmitted + 1)
    missing = [s for s in expected if s not in replies]
    # longest run of consecutive missing sequence numbers
    best_len, best_first, run_len, run_first = 0, None, 0, None
    for s in expected:
        if s in replies:
            run_len = 0
            continue
        if run_len == 0:
            run_first = s
        run_len += 1
        if run_len > best_len:
            best_len, best_first = run_len, run_first
    outage_s = None
    if best_len:
        before = [replies[s][0] for s in replies if s < best_first]
        after = [replies[s][0] for s in replies if s >= best_first + best_len]
        if before and after:
            outage_s = min(after) - max(before)
    rtts = [r for _, r in replies.values()]
    stamps = [t for t, _ in replies.values()]
    return {
        'transmitted': transmitted,
        'received': len(replies),
        'lost': len(missing),
        'loss_pct': (100.0 * len(missing) / transmitted) if transmitted else None,
        'duplicates': duplicates,
        'errors': len(errors),
        'first_error': errors[0][2] if errors else None,
        'span_s': (max(stamps) - min(stamps)) if len(stamps) >= 2 else None,
        'rtt_min_ms': min(rtts) if rtts else None,
        'rtt_median_ms': percentile(rtts, 50),
        'rtt_mean_ms': (sum(rtts) / len(rtts)) if rtts else None,
        'rtt_p95_ms': percentile(rtts, 95),
        'rtt_p99_ms': percentile(rtts, 99),
        'rtt_max_ms': max(rtts) if rtts else None,
        'rtt_above_ms': {f'{th:g}': sum(1 for r in rtts if r > th) for th in RTT_THRESHOLDS_MS},
        'longest_missing_run': best_len,
        'longest_missing_run_first_seq': best_first,
        'longest_outage_s': outage_s if outage_s is not None else (best_len * interval if best_len else 0.0),
    }


def _f(v, d=2):
    return '-' if v is None else (f'{v:.{d}f}' if isinstance(v, float) else str(v))


def to_markdown(label, s):
    above = ', '.join(f'> {k} ms: {v}' for k, v in s['rtt_above_ms'].items())
    return '\n'.join([
        '| Link | Sent | Received | Loss [%] | RTT min / median / mean / p95 / p99 / max [ms] | '
        'Longest outage | Dup / errors |',
        '|---|---|---|---|---|---|---|',
        f'| {label} | {s["transmitted"]} | {s["received"]} | {_f(s["loss_pct"], 3)} | '
        f'{_f(s["rtt_min_ms"])} / {_f(s["rtt_median_ms"])} / {_f(s["rtt_mean_ms"])} / '
        f'{_f(s["rtt_p95_ms"])} / {_f(s["rtt_p99_ms"])} / {_f(s["rtt_max_ms"])} | '
        f'{s["longest_missing_run"]} replies, {_f(s["longest_outage_s"])} s | '
        f'{s["duplicates"]} / {s["errors"]} |',
        '',
        f'RTT above: {above}. Span of replies: {_f(s["span_s"], 1)} s.'
        + (f' First error: {s["first_error"]}' if s['first_error'] else ''),
    ])


def main(argv=None):
    p = argparse.ArgumentParser(description='Summarise a ping -D -O log (T4.2.e).')
    p.add_argument('log')
    p.add_argument('--interval', type=float, default=0.2, help='ping -i value [s]')
    p.add_argument('--label', default=None)
    p.add_argument('--json', action='store_true', help='print JSON instead of Markdown')
    args = p.parse_args(argv)
    with open(args.log, errors='replace') as f:
        s = summarise(f, args.interval)
    if args.json:
        print(json.dumps(s, indent=2))
    else:
        print(to_markdown(args.label or args.log, s))
    return 0


if __name__ == '__main__':
    sys.exit(main())
