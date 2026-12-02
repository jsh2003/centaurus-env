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
Tests of the pure helpers of verify_bag.py and verify_requirements.py (2 Dec 2026, Hof).

Run: python3 -m pytest scripts/session/tests (no ROS needed). The bag reading itself was checked
against the lab bags of 2 Dec (R7a 0.96 / 1.065 s, R7b 1.158 / 0.957 s, R7c 0.889 s).
"""

from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import verify_bag  # noqa: E402, I100
import verify_requirements  # noqa: E402, I201

NS = '/r100_0135'


def twist(v):
    """Return an Odometry-like message with planar speed v."""
    lin = SimpleNamespace(x=v, y=0.0)
    return SimpleNamespace(twist=SimpleNamespace(twist=SimpleNamespace(linear=lin)))


def empty_data():
    """Return the topic dict verify_bag.read_bag would build, all empty."""
    keys = ['/centaurus/task_status', '/centaurus/operator_heartbeat', '/centaurus/heartbeat',
            '/centaurus/arm/status', '/centaurus/base/status', f'{NS}/platform/joint_states',
            f'{NS}/platform/odom', f'{NS}/platform/odom/filtered', f'{NS}/platform/cmd_vel',
            f'{NS}/centaurus/cmd_vel']
    return {k: [] for k in keys}


def test_loss_ignores_short_heartbeat_pauses():
    """Take the last heartbeat before the long cut, not before a 0.4 s jitter pause."""
    data = empty_data()
    times = [10 + 0.1 * i for i in range(30)] + [13.3, 13.4] + [25 + 0.1 * i for i in range(5)]
    data['/centaurus/operator_heartbeat'] = [(t, None) for t in times]
    assert verify_bag.loss_time('operator', data, NS, 10.0, 40.0) == 13.4


def test_still_needs_one_second_below_the_threshold():
    """Report the first sample from which the speed stays below 5 mm/s for 1 s."""
    samples = [(100 + 0.02 * i, twist(0.1 if i < 25 else (0.003 if i < 30 else 0.0)))
               for i in range(150)]
    assert abs(verify_bag.still_after(samples, 100.0, 102.0) - 100.5) < 1e-9


def test_still_is_none_while_the_base_keeps_moving():
    """Return None when the base never stands still (e.g. the stop failed)."""
    samples = [(100 + 0.02 * i, twist(0.1)) for i in range(150)]
    assert verify_bag.still_after(samples, 100.0, 102.0) is None


def test_ping_counts_from_a_ping_log():
    """Count sent (highest icmp_seq) and received replies of a ping -D log."""
    log = ('[1.0] 64 bytes from 192.168.4.2: icmp_seq=1 ttl=64 time=2 ms\n'
           '[1.4] 64 bytes from 192.168.4.2: icmp_seq=3 ttl=64 time=2 ms\n')
    assert verify_requirements.ping_counts(log) == (3, 2)


def test_every_stage_has_requirements_and_a_method():
    """Keep the stage list, the requirement map and the stage methods in step."""
    for stage in verify_requirements.STAGES:
        assert stage in verify_requirements.REQUIREMENTS
        assert hasattr(verify_requirements.Verifier, f'stage_{stage}')
