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
L1 TDD tests for centaurus_base.core.watchdog (SD5.3, SR-4, SR-5, FR-8).

TDD: written before the implementation. xfail(raises=NotImplementedError, strict=True) keeps CI
green while the stub raises; a wrong implementation fails (AssertionError); a correct one XPASSes
and strict=True fails until the owner removes the marker (red -> green -> refactor).
Edge cases: no input yet, stale odometry, timeout boundary, latch until reset.

Called by: pytest (colcon test). Calls: centaurus_base.core.watchdog.
Units and frames: seconds on the FakeClock.
Deliberately NOT done here: no ROS (L1), no implementation (tests only).

Owner role: base motion layer (Lartey; system identification with Hof) (module under test),
    reviewed by verification (Rico).
"""

from centaurus_base.core.watchdog import Watchdog, WatchdogConfig
import pytest

tdd_red = pytest.mark.xfail(raises=NotImplementedError, strict=True,
                            reason='TDD red - SD5.3: watchdog not implemented')

CONFIG = WatchdogConfig(heartbeat_timeout_s=0.5, odom_timeout_s=0.5)


def fresh_watchdog(clock):
    """Return a watchdog fed with heartbeat and odometry at the current fake time."""
    watchdog = Watchdog(CONFIG)
    watchdog.feed_heartbeat(clock())
    watchdog.feed_odometry(clock())
    return watchdog


@tdd_red
def test_stops_before_first_inputs(fake_clock):
    """
    Report stop before any heartbeat or odometry arrived (nothing is fresh yet).

    Requirement: SR-5.
    """
    verdict = Watchdog(CONFIG).evaluate(fake_clock())
    assert verdict.stop and verdict.reasons


@tdd_red
def test_fresh_inputs_allow_motion(fake_clock):
    """
    Allow motion when all inputs are fresh.

    Requirement: SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    assert not watchdog.evaluate(fake_clock.advance(0.1)).stop


@tdd_red
def test_stale_odometry_stops_with_reason(fake_clock):
    """
    Stop when odometry is older than 0.5 s; the reason says 'odometry' and 'stale'.

    Requirement: SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    fake_clock.advance(0.6)
    watchdog.feed_heartbeat(fake_clock())
    verdict = watchdog.evaluate(fake_clock())
    assert verdict.stop
    assert any('odometry' in r and 'stale' in r for r in verdict.reasons)


@tdd_red
def test_timeout_boundary_is_still_fresh(fake_clock):
    """
    Treat a gap of exactly the timeout as fresh, a longer gap as stale.

    Requirement: SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    assert not watchdog.evaluate(fake_clock.advance(0.5)).stop
    assert watchdog.evaluate(fake_clock.advance(0.001)).stop


@tdd_red
def test_missing_heartbeat_stops(fake_clock):
    """Stop when the coordinator heartbeat is missing for > 0.5 s (SR-5 connection loss)."""
    watchdog = fresh_watchdog(fake_clock)
    fake_clock.advance(0.7)
    watchdog.feed_odometry(fake_clock())
    verdict = watchdog.evaluate(fake_clock())
    assert verdict.stop and any('heartbeat' in r for r in verdict.reasons)


@tdd_red
def test_estop_and_link_loss_stop_immediately(fake_clock):
    """
    Stop immediately on e-stop and on Wi-Fi link loss.

    Requirement: SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    watchdog.set_estop(True)
    assert watchdog.evaluate(fake_clock()).stop
    other = fresh_watchdog(fake_clock)
    other.set_link(False)
    assert other.evaluate(fake_clock()).stop


@tdd_red
def test_estop_without_messages_does_not_stop(fake_clock):
    """
    Keep moving when the e-stop topic never publishes (sim has no publisher, 12 Nov).

    Requirement: SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    fake_clock.advance(0.3)
    watchdog.feed_heartbeat(fake_clock())
    watchdog.feed_odometry(fake_clock())
    assert not watchdog.evaluate(fake_clock()).stop
    watchdog.set_estop(False)
    assert not watchdog.evaluate(fake_clock()).stop


@tdd_red
def test_latch_holds_until_reset(fake_clock):
    """Stay stopped after inputs recover until reset() succeeds (SR-4)."""
    watchdog = fresh_watchdog(fake_clock)
    fake_clock.advance(1.0)
    assert watchdog.evaluate(fake_clock()).stop
    watchdog.feed_heartbeat(fake_clock())
    watchdog.feed_odometry(fake_clock())
    assert watchdog.evaluate(fake_clock()).stop
    assert watchdog.reset(fake_clock())
    assert not watchdog.evaluate(fake_clock()).stop


@tdd_red
def test_reset_refused_while_inputs_stale(fake_clock):
    """
    Refuse to clear the latch while odometry is still stale.

    Requirement: SR-4, SR-5.
    """
    watchdog = fresh_watchdog(fake_clock)
    fake_clock.advance(1.0)
    watchdog.evaluate(fake_clock())
    watchdog.feed_heartbeat(fake_clock())
    assert not watchdog.reset(fake_clock())
    assert watchdog.evaluate(fake_clock()).stop
