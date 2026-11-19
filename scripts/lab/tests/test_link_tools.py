"""Tests for the pure logic of link_stability.py and ping_stats.py (no ROS needed)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import link_stability as ls  # noqa: E402
import ping_stats as ps  # noqa: E402


def args_for(argv):
    return ls.build_parser().parse_args(argv)


VM_OK = ['--label', 'vm', '--duration', '1800', '--probe-rate', '10',
         '--topic', 'odom', '/r100_0135/platform/odom/filtered', 'nav_msgs/msg/Odometry',
         '--topic', 'arm', '/r100_0135/platform/joint_states', 'sensor_msgs/msg/JointState',
         '--require-joint', 'arm', 'arm_0_joint_1']
ROBOT_OK = ['--label', 'robot', '--duration', '1920', '--echo',
            '--topic', 'arm', '/r100_0135/platform/joint_states', 'sensor_msgs/msg/JointState',
            '--require-joint', 'arm', 'arm_0_joint_1',
            '--topic', 'wifi', '/r100_0135/platform/wifi_connected', 'std_msgs/msg/Bool']


def test_documented_commands_are_accepted():
    assert ls.validate_args(args_for(VM_OK)) == []
    assert ls.validate_args(args_for(ROBOT_OK)) == []


@pytest.mark.parametrize('extra, fragment', [
    (['--probe-topic', '/r100_0135/cmd_vel'], 'publishes only under /centaurus_test/'),
    (['--echo-topic', '/r100_0135/platform/cmd_vel'], 'publishes only under /centaurus_test/'),
    (['--echo'], 'exclude each other'),
    (['--probe-rate', '200'], 'must be in (0, 50]'),
    (['--thresholds', 'a,b'], 'not a comma-separated list'),
])
def test_refusals_with_reason(extra, fragment):
    problems = ls.validate_args(args_for(VM_OK + extra))
    assert any(fragment in p for p in problems), problems


@pytest.mark.parametrize('duration', ['0', '-5', '20000'])
def test_duration_must_be_limited(duration):
    argv = [a for a in VM_OK]
    argv[argv.index('--duration') + 1] = duration
    assert any('time limit' in p for p in ls.validate_args(args_for(argv)))


def test_require_joint_needs_a_jointstate_topic():
    argv = ['--label', 'vm', '--duration', '10',
            '--topic', 'odom', '/x/odom', 'nav_msgs/msg/Odometry', '--require-joint', 'odom', 'j1']
    assert any('needs sensor_msgs/msg/JointState' in p for p in ls.validate_args(args_for(argv)))
    argv = ['--label', 'vm', '--duration', '10', '--topic', 'a', '/x', 'std_msgs/msg/Bool',
            '--require-joint', 'arm', 'j1']
    assert any('no --topic with that label' in p for p in ls.validate_args(args_for(argv)))


def test_reserved_and_duplicate_labels():
    argv = ['--label', 'vm', '--duration', '10', '--topic', 'probe_in', '/x', 'std_msgs/msg/Bool',
            '--topic', 'a', '/y', 'std_msgs/msg/Bool', '--topic', 'a', '/z', 'std_msgs/msg/Bool']
    problems = ls.validate_args(args_for(argv))
    assert any('reserved' in p for p in problems)
    assert any('duplicate' in p for p in problems)


def test_percentile_nearest_rank():
    assert ls.percentile([], 50) is None
    assert ls.percentile([3, 1, 2], 50) == 2
    assert ls.percentile(list(range(1, 101)), 99) == 99
    assert ls.percentile(list(range(1, 101)), 100) == 100


def test_gap_stats_counts_gaps_and_trailing_silence():
    g = ls.GapStats('t', (0.1, 0.3, 0.5, 1.0))
    for t in [0.0, 0.05, 0.10, 0.45, 0.50, 1.60]:  # gaps .05 .05 .35 .05 1.10
        g.add(10.0 + t)
    s = g.summary(start=10.0, end=12.0)  # trailing silence 0.40
    assert s['messages'] == 6
    assert s['gap_max_s'] == pytest.approx(1.10)
    assert s['gap_max_at_s'] == pytest.approx(0.50)
    assert s['gaps_above'] == {'0.1': 3, '0.3': 3, '0.5': 1, '1': 1}
    assert s['silence_at_end_s'] == pytest.approx(0.40)
    events = g.events(end=12.0)
    assert [round(e[2], 2) for e in events] == [0.35, 1.10, 0.40]
    assert events[-1][3] is True


def test_gap_stats_empty_topic():
    g = ls.GapStats('t')
    s = g.summary(start=0.0, end=5.0)
    assert s['messages'] == 0 and s['rate_hz'] is None
    assert s['silence_at_end_s'] == 5.0
    assert s['gap_max_s'] == 5.0 and s['gaps_above'] == {'0.1': 1, '0.3': 1, '0.5': 1, '1': 1}
    assert g.window(0.0, 5.0) == (0, None)


def test_window_includes_gap_into_window_and_open_silence():
    g = ls.GapStats('t')
    for t in [0.0, 1.0, 9.5, 10.5, 11.0]:
        g.add(t)
    n, gap = g.window(10.0, 20.0)
    assert n == 2
    assert gap == pytest.approx(9.0)  # silence 11.0 -> 20.0
    n, gap = g.window(1.0, 10.6)
    assert n == 2 and gap == pytest.approx(8.5)  # 1.0 -> 9.5


def test_minute_table():
    g = ls.GapStats('t')
    for t in [0.0, 30.0, 61.0, 62.0, 179.0]:
        g.add(t)
    assert g.minute_table(0.0, 180.0) == [(0, 2, 30.0), (1, 2, 31.0), (2, 1, 117.0)]


def test_bool_track():
    b = ls.BoolTrack()
    for t, v in [(0.0, True), (1.0, True), (5.0, False), (7.0, True), (8.0, True)]:
        b.observe(t, v)
    s = b.summary(0.0, 10.0)
    assert s['initial'] is True and s['changes'] == 2
    assert s['false_total_s'] == pytest.approx(2.0)
    assert s['change_times_s'] == [5.0, 7.0]


def test_probe_stats_loss_rtt_and_runs():
    p = ls.ProbeStats()
    for seq in range(1, 11):
        p.on_send(seq, seq * 0.1, 1000.0 + seq)
    for seq in [1, 2, 3, 7, 8, 9, 10]:      # 4, 5, 6 lost
        p.on_echo(seq, seq * 0.1 + 0.005)
    p.on_echo(3, 1.0)                        # duplicate
    p.on_echo(99, 1.0)                       # unknown
    s = p.summary()
    assert (s['sent'], s['echoed'], s['lost']) == (10, 7, 3)
    assert s['loss_pct'] == pytest.approx(30.0)
    assert s['longest_lost_run'] == 3 and s['longest_lost_run_first_seq'] == 4
    assert s['unexpected'] == 2
    assert s['rtt_max_ms'] == pytest.approx(5.0)
    rtts, missing = p.window(0.35, 0.65)    # seqs 4, 5, 6
    assert rtts == [] and missing == 3


def test_seq_stats():
    q = ls.SeqStats()
    for seq in [5, 6, 6, 9, 10]:
        q.add(seq)
    s = q.summary()
    assert s['expected'] == 6 and s['unique'] == 4 and s['missing'] == 2
    assert s['duplicates'] == 1 and s['longest_missing_run'] == 2
    assert ls.SeqStats().summary()['received'] == 0


def test_write_outputs(tmp_path):
    g = ls.GapStats('arm')
    for t in [0.0, 0.1, 0.2, 0.9]:
        g.add(t)
    pin = ls.GapStats('probe_in')
    for t in [0.0, 0.1]:
        pin.add(t)
    q = ls.SeqStats()
    q.add(1)
    q.add(2)
    meta = {'version': ls.VERSION, 'label': 'robot', 'host': 'h', 'start_wall': 'x', 'duration_s': 2.0,
            'measured_s': 2.0, 'interrupted': False, 'thresholds_s': [0.1, 0.3, 0.5, 1.0],
            'topics': [['arm', '/a', 'sensor_msgs/msg/JointState']], 'require_joint': {'arm': 'j1'},
            'probe_rate_hz': 0.0, 'echo': True, 'probe_topic': ls.DEFAULT_PROBE_TOPIC,
            'echo_topic': ls.DEFAULT_ECHO_TOPIC, 'command': 'x',
            'env': {'RMW_IMPLEMENTATION': 'r', 'ROS_DOMAIN_ID': '0', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'S'}}
    result, text = ls.write_outputs(str(tmp_path), meta, {'arm': g, 'probe_in': pin}, {}, None, q,
                                    0.0, 2.0, 1700000000.0, 0.0)
    for name in ['summary.md', 'summary.json', 'gaps.csv', 'minutes.csv', 'probe_in.csv']:
        assert os.path.exists(tmp_path / name)
    assert result['topics']['probe_in']['silence_at_end_s'] == 0.0   # no open gap after the VM stopped
    assert result['topics']['arm']['gap_max_s'] == pytest.approx(1.1)  # 0.9 -> end 2.0
    assert '| arm | 4 |' in text


PING_LOG = """PING 192.168.4.2 (192.168.4.2) 56(84) bytes of data.
[1763550000.000000] 64 bytes from 192.168.4.2: icmp_seq=1 ttl=64 time=4.75 ms
[1763550000.200000] 64 bytes from 192.168.4.2: icmp_seq=2 ttl=64 time=5.10 ms
[1763550000.400000] no answer yet for icmp_seq=3
[1763550000.600000] no answer yet for icmp_seq=4
[1763550000.800000] 64 bytes from 192.168.4.2: icmp_seq=5 ttl=64 time=120 ms
[1763550000.801000] 64 bytes from 192.168.4.2: icmp_seq=5 ttl=64 time=121 ms (DUP!)
[1763550001.000000] 64 bytes from 192.168.4.2: icmp_seq=6 ttl=64 time=0.294 ms
[1763550001.200000] From 192.168.4.196 icmp_seq=7 Destination Host Unreachable

--- 192.168.4.2 ping statistics ---
7 packets transmitted, 4 received, +1 duplicates, +1 errors, 42.8571% packet loss, time 1201ms
rtt min/avg/max/mdev = 0.294/32.536/120.000/50.000 ms
"""


def test_ping_stats():
    s = ps.summarise(PING_LOG.splitlines(True))
    assert (s['transmitted'], s['received'], s['lost']) == (7, 4, 3)
    assert s['duplicates'] == 1 and s['errors'] == 1
    assert s['loss_pct'] == pytest.approx(300 / 7)
    assert s['longest_missing_run'] == 2 and s['longest_missing_run_first_seq'] == 3
    assert s['longest_outage_s'] == pytest.approx(0.6)  # reply 2 at .2 -> reply 5 at .8
    assert s['rtt_max_ms'] == 120.0 and s['rtt_min_ms'] == 0.294
    assert s['rtt_above_ms']['100'] == 1
    assert '| x | 7 | 4 |' in ps.to_markdown('x', s)


def test_ping_stats_without_summary_line():
    lines = PING_LOG.splitlines(True)[:5]   # cut after seq 4
    s = ps.summarise(lines)
    assert s['transmitted'] == 4 and s['lost'] == 2
