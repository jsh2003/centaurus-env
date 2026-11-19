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
Base watchdog: stop on stale odometry, missing heartbeat, e-stop or lost link (SD5.3, SR-5, FR-8).

Owner role: base motion layer (SD5.3); behaviour reviewed by safety (Rico).

What it does:
    Pure timer logic, time passed in explicitly (now_s) so tests use a FakeClock. evaluate()
    reports stop = True when any input is stale or unsafe; the node then publishes zero velocity
    in the SAME control cycle, which keeps the stop well below 1 s (SR-5).
    Once tripped, the watchdog LATCHES (SR-4: nothing moves until a restart): reset() only clears
    the latch when all inputs are fresh again, and base_interface only calls it when a new MoveBase
    goal arrives (task_server sends new goals only after the operator reset).

Inputs and default timeouts (common.yaml, proposals):
    heartbeat from task_server   base.heartbeat_timeout_s = 0.5 s
    odometry from PoseSource      base.odom_timeout_s = 0.5 s
    e-stop topic (true = active)  immediate
    Wi-Fi link (false = lost)     immediate, only if base.wifi_topic is configured
Before the first heartbeat / odometry sample the watchdog reports stop (not yet fresh).
The e-stop input is event-like: only a received True stops. Silence is NOT a stop, because the
sim has the topic without any publisher (verified 12 Nov); missing heartbeat or odometry is.
Time is the monotonic wall clock on purpose, also in sim (use_sim_time only affects stamps):
safety limits hold in real time, and the sim runs with a real-time factor below 1 under load.
A gap exactly equal to the timeout is still fresh (boundary inclusive), longer is stale.

Called by: base_interface_node (control timer).
Calls: nothing.

Units: seconds (monotonic clock of the node host).

Deliberately NOT done here: no publishing (node), no stop of the arm (task_server / arm_interface),
    no hardware e-stop (the Ridgeback's own stop chain stays the primary safety function).
"""

from dataclasses import dataclass

_BOUNDARY_SLACK_S = 1e-9  # a gap equal to the timeout is still fresh


@dataclass(frozen=True)
class WatchdogConfig:
    """
    Watchdog timeouts.

    Attributes
    ----------
    heartbeat_timeout_s
        Maximum heartbeat gap [s] (base.heartbeat_timeout_s).
    odom_timeout_s
        Maximum odometry gap [s] (base.odom_timeout_s).

    """

    heartbeat_timeout_s: float
    odom_timeout_s: float


@dataclass(frozen=True)
class WatchdogVerdict:
    """
    Result of one evaluation.

    Attributes
    ----------
    stop
        True if the base must stop now (or stay stopped because the latch is set).
    reasons
        Human-readable reasons, e.g. ('odometry stale: 0.62 s > 0.50 s',).

    """

    stop: bool
    reasons: tuple[str, ...] = ()


class Watchdog:
    """Latching watchdog for the base."""

    def __init__(self, config: WatchdogConfig) -> None:
        """
        Create the watchdog in the not-yet-fresh (stopping) state.

        Parameters
        ----------
        config
            Timeouts.

        """
        self.config = config
        self.last_heartbeat_s: float | None = None
        self.last_odom_s: float | None = None
        self.estop = False
        self.link_ok = True
        self.latched = False
        self.latch_reasons: tuple[str, ...] = ()

    def feed_heartbeat(self, now_s: float) -> None:
        """
        Record the arrival time [s] of a heartbeat.

        Parameters
        ----------
        now_s
            Arrival time [s] of the heartbeat (monotonic clock).

        """
        self.last_heartbeat_s = now_s

    def feed_odometry(self, now_s: float) -> None:
        """
        Record the arrival time [s] of an odometry sample.

        Parameters
        ----------
        now_s
            Arrival time [s] of the odometry sample (monotonic clock).

        """
        self.last_odom_s = now_s

    def set_estop(self, active: bool) -> None:
        """
        Record the e-stop state (true = stop active).

        Parameters
        ----------
        active
            True if the e-stop reports an active stop.

        """
        self.estop = bool(active)

    def set_link(self, connected: bool) -> None:
        """
        Record the Wi-Fi link state (false = connection lost).

        Parameters
        ----------
        connected
            False if the Wi-Fi link is lost.

        """
        self.link_ok = bool(connected)

    def evaluate(self, now_s: float) -> WatchdogVerdict:
        """
        Return whether the base must stop now.

        Parameters
        ----------
        now_s
            Current time [s], same clock as the feed_* calls.

        Returns
        -------
            WatchdogVerdict(stop, reasons). When a new reason appears the latch is set and stays
            set (stop = True) until reset() succeeds.

        """
        reasons = self._current_reasons(now_s)
        if reasons and not self.latched:
            self.latched = True
            self.latch_reasons = reasons  # the cause that tripped the latch is kept
        return WatchdogVerdict(self.latched, self.latch_reasons if self.latched else ())

    def _current_reasons(self, now_s: float) -> tuple[str, ...]:
        """
        Return the reasons to stop from the current inputs alone (without the latch).

        Parameters
        ----------
        now_s
            Current time [s], same clock as the feed_* calls.

        Returns
        -------
        tuple[str, ...]
            One reason per stale or unsafe input; empty if all inputs are fresh and safe.

        """
        reasons = []
        for what, last, timeout in (('heartbeat', self.last_heartbeat_s,
                                     self.config.heartbeat_timeout_s),
                                    ('odometry', self.last_odom_s, self.config.odom_timeout_s)):
            if last is None:
                reasons.append(f'{what} missing: none received yet')
            elif now_s - last > timeout + _BOUNDARY_SLACK_S:
                reasons.append(f'{what} stale: {now_s - last:.2f} s > {timeout:.2f} s')
        if self.estop:
            reasons.append('e-stop active')
        if not self.link_ok:
            reasons.append('Wi-Fi link lost')
        return tuple(reasons)

    def reset(self, now_s: float) -> bool:
        """
        Clear the latch if all inputs are fresh and safe now; return True on success.

        Parameters
        ----------
        now_s
            Current time [s], same clock as the feed_* calls.

        Returns
        -------
        bool
            True if the latch was cleared.

        """
        if self._current_reasons(now_s):
            return False
        self.latched = False
        self.latch_reasons = ()
        return True
