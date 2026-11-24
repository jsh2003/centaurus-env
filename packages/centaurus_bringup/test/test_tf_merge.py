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
L1 TDD tests: merge logic of the RViz digital shadow (D4, AP-S1, FR-1, FR-2).

RViz reads ONE TF topic pair, but the real robot publishes two TF trees (base on /r100_0135/tf*,
arm on /r100_0135/manipulators/tf*, record of 19 Nov). The static part must be merged into one
cumulative set: a transient_local publisher keeps only its last message, so republishing the
inputs one by one would lose the other tree for late subscribers such as RViz.
Also checks the stamp-age monitor that measures the robot/laptop clock offset seen by RViz, and
the rate limiter that keeps a 1 kHz arm TF stream (controller manager at 1000 Hz, 19 Nov) from
overloading the Python relay on the laptop VM.

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin) (module under
    test), reviewed by verification (Rico).
Called by: pytest (colcon test). Calls: centaurus_bringup.core.tf_merge.
Units and frames: m, quaternions, stamps in ns, ages in s; frame names as on the robot.
Deliberately NOT done here: no ROS (L1); the node is tested in test_tf_shadow_relay_node.py.
"""

from centaurus_bringup.core.tf_merge import (
    RateLimiter, StampAgeMonitor, StaticEntry, StaticTransformSet)
import pytest

BASE = '/r100_0135/tf_static'
ARM = '/r100_0135/manipulators/tf_static'
IDENTITY = (0.0, 0.0, 0.0, 1.0)


def entry(parent, child, source, z=0.0, payload=None):
    """Return a StaticEntry with translation (0, 0, z) and no rotation."""
    return StaticEntry(parent=parent, child=child, translation=(0.0, 0.0, z),
                       rotation=IDENTITY, source=source,
                       payload=payload if payload is not None else f'{parent}->{child}@{z}')


def base_tree():
    """Return the static base entries (chassis and the arm mount, as in the sim TF)."""
    return [entry('base_link', 'chassis_link', BASE),
            entry('chassis_link', 'default_mount', BASE, z=0.295)]


def arm_tree():
    """Return the static arm entries (root default_mount, record of 19 Nov)."""
    return [entry('default_mount', 'arm_0_base_link', ARM),
            entry('arm_0_bracelet_link', 'arm_0_end_effector_link', ARM, z=-0.06)]


def children(merged):
    """Return the child frames of a merged set."""
    return [e.child for e in merged.entries()]


def test_empty_set_has_no_entries():
    """Start empty: nothing to publish before the first input arrives."""
    merged = StaticTransformSet()
    assert len(merged) == 0
    assert merged.payloads() == []


def test_first_input_is_a_change():
    """Report a change for the first entries so the node publishes the set."""
    merged = StaticTransformSet()
    result = merged.update(base_tree())
    assert result.changed
    assert result.conflicts == []
    assert len(merged) == 2


def test_resent_identical_input_is_no_change():
    """Ignore an identical resend (latched republish): no republish storm."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    result = merged.update(base_tree())
    assert not result.changed
    assert result.conflicts == []


def test_both_trees_are_kept_whatever_the_order():
    """Keep base AND arm in the set; later updates of one tree never drop the other (FR-1)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    merged.update(arm_tree())
    merged.update(base_tree())
    assert set(children(merged)) == {'chassis_link', 'default_mount', 'arm_0_base_link',
                                     'arm_0_end_effector_link'}


def test_one_message_with_part_of_a_tree_keeps_the_rest():
    """Keep frames that a later message of the same source does not repeat (cumulative)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    merged.update([entry('base_link', 'imu_0_link', BASE)])
    assert set(children(merged)) == {'chassis_link', 'default_mount', 'imu_0_link'}


def test_entries_are_sorted_by_child_frame():
    """Publish in a deterministic order (child frame), independent of the arrival order."""
    merged = StaticTransformSet()
    merged.update(arm_tree())
    merged.update(base_tree())
    assert children(merged) == sorted(children(merged))


def test_payload_is_passed_through_unchanged():
    """Return the original message object, so the node republishes what it received."""
    marker = object()
    merged = StaticTransformSet()
    merged.update([entry('base_link', 'chassis_link', BASE, payload=marker)])
    assert merged.payloads() == [marker]


def test_same_source_new_value_replaces_old_without_conflict():
    """Accept a new value from the same source (e.g. robot_state_publisher restarted)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    result = merged.update([entry('chassis_link', 'default_mount', BASE, z=0.300)])
    assert result.changed
    assert result.conflicts == []
    mount = [e for e in merged.entries() if e.child == 'default_mount'][0]
    assert mount.translation[2] == pytest.approx(0.300)


def test_identical_frame_from_both_sources_is_no_conflict():
    """Accept the same transform from two sources (both trees may contain the mount)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    result = merged.update([entry('chassis_link', 'default_mount', ARM, z=0.295)])
    assert not result.changed
    assert result.conflicts == []


def test_other_parent_from_other_source_is_a_conflict_and_latest_wins():
    """Report a child claimed by two sources with different parents; keep the latest (as tf2)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    result = merged.update([entry('top_link', 'default_mount', ARM, z=0.015)])
    assert result.changed
    assert len(result.conflicts) == 1
    conflict = result.conflicts[0]
    assert conflict.child == 'default_mount'
    assert (conflict.old_parent, conflict.new_parent) == ('chassis_link', 'top_link')
    assert (conflict.old_source, conflict.new_source) == (BASE, ARM)
    mount = [e for e in merged.entries() if e.child == 'default_mount'][0]
    assert mount.parent == 'top_link'


def test_other_value_from_other_source_is_a_conflict():
    """Report two sources that disagree on the same transform (same parent, other value)."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    result = merged.update([entry('chassis_link', 'default_mount', ARM, z=0.5)])
    assert result.changed
    assert [c.child for c in result.conflicts] == ['default_mount']


def test_duplicate_child_within_one_update_keeps_the_last():
    """Treat a message that lists one child twice like two updates in a row."""
    merged = StaticTransformSet()
    merged.update([entry('base_link', 'chassis_link', BASE, z=0.1),
                   entry('base_link', 'chassis_link', BASE, z=0.2)])
    assert len(merged) == 1
    assert merged.entries()[0].translation[2] == pytest.approx(0.2)


def test_sources_lists_the_frames_per_source():
    """Count frames per source for the node's status report."""
    merged = StaticTransformSet()
    merged.update(base_tree())
    merged.update(arm_tree())
    assert merged.frames_per_source() == {BASE: 2, ARM: 2}


# --- StampAgeMonitor: robot/laptop clock offset as seen by RViz -------------------------------

SECOND = 1_000_000_000


def test_age_is_receive_time_minus_stamp():
    """Measure age = laptop receive time - robot stamp (positive: robot clock behind)."""
    monitor = StampAgeMonitor()
    for k in range(5):
        monitor.add('/r100_0135/tf', stamp_ns=100 * SECOND + k, receive_ns=100 * SECOND + k
                    + SECOND // 2)
    stats = monitor.summary()['/r100_0135/tf']
    assert stats.count == 5
    assert stats.median_s == pytest.approx(0.5)
    assert stats.min_s == pytest.approx(0.5)
    assert stats.max_s == pytest.approx(0.5)


def test_negative_age_means_robot_clock_ahead():
    """Report a negative age when the robot stamps lie in the laptop's future."""
    monitor = StampAgeMonitor()
    monitor.add('src', stamp_ns=10 * SECOND, receive_ns=7 * SECOND)
    assert monitor.summary()['src'].median_s == pytest.approx(-3.0)


def test_median_ignores_a_single_outlier():
    """Use the median, so one delayed message (Wi-Fi retry) does not shift the estimate."""
    monitor = StampAgeMonitor()
    for age_ms in (4, 5, 5, 6, 900):
        monitor.add('src', stamp_ns=SECOND, receive_ns=SECOND + age_ms * 1_000_000)
    assert monitor.summary()['src'].median_s == pytest.approx(0.005)
    assert monitor.summary()['src'].max_s == pytest.approx(0.9)


def test_zero_stamps_are_ignored():
    """Ignore stamp 0 (unstamped messages carry no clock information)."""
    monitor = StampAgeMonitor()
    monitor.add('src', stamp_ns=0, receive_ns=5 * SECOND)
    assert monitor.summary() == {}


def test_sources_are_separate_and_reset_clears():
    """Keep one estimate per input topic; reset starts a new reporting window."""
    monitor = StampAgeMonitor()
    monitor.add('a', stamp_ns=SECOND, receive_ns=2 * SECOND)
    monitor.add('b', stamp_ns=SECOND, receive_ns=SECOND)
    summary = monitor.summary()
    assert summary['a'].median_s == pytest.approx(1.0)
    assert summary['b'].median_s == pytest.approx(0.0)
    monitor.reset()
    assert monitor.summary() == {}


def test_window_is_bounded():
    """Keep at most `window` samples per source (constant memory on a long session)."""
    monitor = StampAgeMonitor(window=3)
    for age_s in (9, 9, 1, 1, 1):
        monitor.add('src', stamp_ns=SECOND, receive_ns=SECOND + age_s * SECOND)
    stats = monitor.summary()['src']
    assert stats.count == 3
    assert stats.median_s == pytest.approx(1.0)


def test_window_must_be_positive():
    """Refuse a window below 1 sample."""
    with pytest.raises(ValueError):
        StampAgeMonitor(window=0)


# --- RateLimiter: cap dynamic TF per input and frame set ---------------------------------------

def test_rate_limiter_caps_a_fast_stream():
    """Forward at most max_rate_hz messages per key (1 kHz in, 100 Hz out)."""
    limiter = RateLimiter(max_rate_hz=100.0)
    forwarded = sum(limiter.allow('arm', k * 0.001) for k in range(1000))
    assert forwarded == pytest.approx(100, abs=1)


def test_rate_limiter_passes_slower_streams_untouched():
    """Forward every message of a stream below the cap (EKF 30 Hz, wheel joints 16 Hz)."""
    limiter = RateLimiter(max_rate_hz=100.0)
    assert all(limiter.allow('odom', k / 30.0) for k in range(90))


def test_rate_limiter_keys_are_independent():
    """Limit each key on its own: another frame set of the same input is not delayed."""
    limiter = RateLimiter(max_rate_hz=10.0)
    assert limiter.allow(('base', frozenset({'base_link'})), 0.0)
    assert limiter.allow(('base', frozenset({'front_left_wheel_link'})), 0.01)
    assert not limiter.allow(('base', frozenset({'base_link'})), 0.05)
    assert limiter.allow(('base', frozenset({'base_link'})), 0.1)


def test_rate_limiter_zero_means_no_limit():
    """Forward everything with max_rate_hz = 0."""
    limiter = RateLimiter(max_rate_hz=0.0)
    assert all(limiter.allow('arm', k * 1e-6) for k in range(100))


def test_rate_limiter_refuses_negative_rate():
    """Refuse a negative rate."""
    with pytest.raises(ValueError):
        RateLimiter(max_rate_hz=-1.0)
