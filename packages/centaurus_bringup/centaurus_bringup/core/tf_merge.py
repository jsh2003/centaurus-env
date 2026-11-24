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
Merge logic of the RViz digital shadow, without ROS imports (D4, AP-S1, FR-1, FR-2).

What it does:
    StaticTransformSet keeps ONE cumulative set of static transforms from several TF-static
    topics, keyed by child frame. The real robot publishes two trees (base on /r100_0135/tf_static,
    arm on /r100_0135/manipulators/tf_static, record of 19 Nov); RViz reads one topic. A
    transient_local publisher keeps only its LAST message, so the relay must republish the whole
    set, never single inputs, or a late subscriber (RViz) would miss the other tree.
    StampAgeMonitor estimates the age of dynamic TF (laptop receive time minus robot stamp) per
    input. With a few ms of Wi-Fi latency the median age is the robot/laptop clock offset that
    makes RViz show frames as old or drop them (the Ridgeback stood at 2023 until 3 Nov, ADR-008).

Called by: centaurus_bringup.tf_shadow_relay (node), test/test_tf_merge.py.
Calls: Python standard library only.

Rules:
    Latest wins for a child frame, as in tf2. Two sources that disagree about one child (other
    parent or other value) are reported as a Conflict, so the node can warn; an identical frame
    from two sources is no conflict (both trees may contain the arm mount).
    An identical resend is no change, so a latched republish does not cause a publish storm.
    Static frames are never removed (static transforms do not expire in tf2 either).

Owner role: bringup / common ROS 2 environment (Hof; Lartey for the Digital Twin).
Units and frames: translation in m, rotation as quaternion (x, y, z, w); stamps in ns; ages in s.
Deliberately NOT done here: no ROS messages are built or read (the node converts), no I/O, no
    dynamic-TF merging (dynamic messages are relayed unchanged), no validation of the tree.
"""

from collections import deque
from dataclasses import dataclass, field
import statistics
from typing import Any, Iterable

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


@dataclass(frozen=True)
class StaticEntry:
    """
    One static transform parent -> child as received from one source topic.

    `payload` is the original message object (e.g. geometry_msgs/TransformStamped); it is returned
    unchanged by StaticTransformSet.payloads() and ignored in comparisons.
    """

    parent: str
    child: str
    translation: Vector3
    rotation: Quaternion
    source: str
    payload: Any = field(default=None, compare=False, repr=False)

    def same_transform(self, other: 'StaticEntry') -> bool:
        """
        Return True if both entries describe the same transform (source and stamp ignored).

        Parameters
        ----------
        other
            Entry to compare with.

        Returns
        -------
        bool
            True if parent, child, translation and rotation are equal.

        """
        return (self.parent, self.child, self.translation, self.rotation) == (
            other.parent, other.child, other.translation, other.rotation)


@dataclass(frozen=True)
class Conflict:
    """Two sources disagree about the transform of one child frame (latest wins)."""

    child: str
    old_parent: str
    new_parent: str
    old_source: str
    new_source: str


@dataclass(frozen=True)
class UpdateResult:
    """Outcome of StaticTransformSet.update: publish again if changed; warn about conflicts."""

    changed: bool
    conflicts: list[Conflict]


class StaticTransformSet:
    """Cumulative set of static transforms from all inputs, keyed by child frame."""

    def __init__(self) -> None:
        """Create an empty set."""
        self._by_child: dict[str, StaticEntry] = {}

    def update(self, entries: Iterable[StaticEntry]) -> UpdateResult:
        """
        Add or replace entries; report whether the set changed and which sources disagree.

        Parameters
        ----------
        entries
            Static transforms of one received message, in message order (a later entry for the
            same child replaces an earlier one, as in tf2).

        Returns
        -------
        UpdateResult
            changed: True if at least one child frame was added or got another transform.
            conflicts: one Conflict per entry that replaced a different transform of the same
            child coming from another source.

        """
        changed = False
        conflicts: list[Conflict] = []
        for new in entries:
            old = self._by_child.get(new.child)
            if old is not None and old.same_transform(new):
                continue  # identical resend, possibly from the other tree: keep, no change
            if old is not None and old.source != new.source:
                conflicts.append(Conflict(child=new.child, old_parent=old.parent,
                                          new_parent=new.parent, old_source=old.source,
                                          new_source=new.source))
            self._by_child[new.child] = new
            changed = True
        return UpdateResult(changed=changed, conflicts=conflicts)

    def entries(self) -> list[StaticEntry]:
        """
        Return all entries sorted by child frame (deterministic output order).

        Returns
        -------
        list[StaticEntry]
            Every stored entry, one per child frame.

        """
        return [self._by_child[child] for child in sorted(self._by_child)]

    def payloads(self) -> list[Any]:
        """
        Return the original message objects of all entries, sorted by child frame.

        Returns
        -------
        list
            The payloads, to be published together as ONE message.

        """
        return [entry.payload for entry in self.entries()]

    def frames_per_source(self) -> dict[str, int]:
        """
        Return the number of stored frames per source topic (for the status report).

        Returns
        -------
        dict[str, int]
            Source topic -> number of child frames whose latest entry came from it.

        """
        counts: dict[str, int] = {}
        for entry in self._by_child.values():
            counts[entry.source] = counts.get(entry.source, 0) + 1
        return counts

    def __len__(self) -> int:
        """Return the number of child frames in the set."""
        return len(self._by_child)


@dataclass(frozen=True)
class AgeStats:
    """Stamp age of one input over the current window [s]; positive = stamp in the past."""

    count: int
    median_s: float
    min_s: float
    max_s: float


class StampAgeMonitor:
    """Age of received stamps per source: receive time on this computer minus header stamp."""

    def __init__(self, window: int = 500) -> None:
        """
        Create an empty monitor.

        Parameters
        ----------
        window
            Maximum number of samples kept per source (oldest dropped first), >= 1.

        Raises
        ------
        ValueError
            If window < 1.

        """
        if window < 1:
            raise ValueError(f'window must be >= 1, got {window}')
        self._window = window
        self._ages: dict[str, deque[float]] = {}

    def add(self, source: str, stamp_ns: int, receive_ns: int) -> None:
        """
        Add one sample; a stamp of 0 carries no clock information and is ignored.

        Parameters
        ----------
        source
            Input topic the message came from.
        stamp_ns
            Header stamp of the message [ns] (robot clock).
        receive_ns
            Receive time on this computer [ns] (same time base as the node clock).

        """
        if stamp_ns == 0:
            return
        ages = self._ages.setdefault(source, deque(maxlen=self._window))
        ages.append((receive_ns - stamp_ns) / 1e9)

    def summary(self) -> dict[str, AgeStats]:
        """
        Return the statistics of the current window per source.

        Returns
        -------
        dict[str, AgeStats]
            Source -> count, median, min and max age [s]; sources without samples are absent.

        """
        return {source: AgeStats(count=len(ages), median_s=statistics.median(ages),
                                 min_s=min(ages), max_s=max(ages))
                for source, ages in self._ages.items() if ages}

    def reset(self) -> None:
        """Start a new window (drop all samples)."""
        self._ages.clear()


class RateLimiter:
    """
    Forward at most max_rate_hz messages per key; 0 = no limit.

    The node uses (input topic, set of child frames) as key: a message kind that repeats faster
    than the cap (e.g. arm TF at the 1 kHz controller rate) is thinned out, while other kinds of
    the same input (odom -> base_link next to the wheel joints) are not delayed. RViz draws at
    30 Hz, so a cap of 100 Hz leaves every normal stream (16-50 Hz) untouched.
    """

    def __init__(self, max_rate_hz: float) -> None:
        """
        Create the limiter.

        Parameters
        ----------
        max_rate_hz
            Maximum forwarded rate per key [Hz], >= 0; 0 disables the limit.

        Raises
        ------
        ValueError
            If max_rate_hz is negative.

        """
        if max_rate_hz < 0.0:
            raise ValueError(f'max_rate_hz must be >= 0, got {max_rate_hz}')
        self._period_s = 1.0 / max_rate_hz if max_rate_hz > 0.0 else 0.0
        self._last_s: dict[Any, float] = {}

    def allow(self, key: Any, now_s: float) -> bool:
        """
        Return True if a message of this key may be forwarded now (and remember the time).

        Parameters
        ----------
        key
            Hashable message kind, e.g. ('/r100_0135/manipulators/tf', frozenset(children)).
        now_s
            Current time [s], monotonic.

        Returns
        -------
        bool
            True if no message of the key was forwarded within the last 1 / max_rate_hz s.

        """
        if self._period_s == 0.0:
            return True
        last = self._last_s.get(key)
        if last is not None and now_s - last < self._period_s - 1e-9:
            return False
        self._last_s[key] = now_s
        return True
