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
L1 test doubles for centaurus_base (pure Python, no ROS) (SD5.3).

FakeClock: replaces time.monotonic; tests advance time explicitly (watchdog, time limits).
FakePoseSource: replaces OdometryPoseSource (seam 1); scripted poses and stamps, can go stale.
RecordingMotionBackend: replaces CmdVelBackend (seam 2); records start/update/stop calls and
    every command "sent", scripted statuses, assert_zero_velocity_sent().
RecordingPublisher: replaces the node's TwistStamped publisher inside CmdVelBackend tests.

Called by: test/conftest.py and all centaurus_base tests.
Calls: centaurus_base.pose_source, centaurus_base.motion_backend, centaurus_base.core.*.

Deliberately NOT done here: no control law, no physics (L2 uses centaurus_tests FakeOdometry).

Owner role: base motion layer (Lartey; system identification with Hof).
Units and frames: m, rad, m/s, rad/s; time in s (FakeClock).
"""

from centaurus_base.core.controller import Twist2D, ZERO_TWIST
from centaurus_base.core.geometry import Pose2D
from centaurus_base.motion_backend import BackendStatus, BackendUpdate, MotionBackend
from centaurus_base.pose_source import PoseSource, TimedPose


class FakeClock:
    """Controllable monotonic clock (seconds)."""

    def __init__(self, start_s: float = 1000.0) -> None:
        """
        Start at start_s [s] (non-zero so 'never fed' differs from 'fed at 0').

        Parameters
        ----------
        start_s
            Initial fake time [s]; non-zero so never fed differs from fed at 0.

        """
        self.now_s = start_s

    def __call__(self) -> float:
        """Return the current fake time [s] (usable as a now_s callable)."""
        return self.now_s

    def advance(self, dt_s: float) -> float:
        """
        Advance the time by dt_s [s] and return the new time.

        Parameters
        ----------
        dt_s
            Time step [s] to advance.

        Returns
        -------
        float
            The new fake time [s].

        """
        self.now_s += dt_s
        return self.now_s


class FakePoseSource(PoseSource):
    """PoseSource with scripted samples."""

    def __init__(self, clock: FakeClock | None = None, frame_id: str = 'odom') -> None:
        """
        Create an empty source (latest() is None until set_pose is called).

        Parameters
        ----------
        clock
            Shared FakeClock; None creates a new one.
        frame_id
            Frame id written into the samples.

        """
        self.clock = clock or FakeClock()
        self.frame_id = frame_id
        self._sample: TimedPose | None = None

    def set_pose(self, x: float, y: float, yaw: float, stamp_s: float | None = None) -> None:
        """
        Store a sample, stamped with the clock's time unless stamp_s is given.

        Parameters
        ----------
        x
            New x position [m] in the fake odometry frame.
        y
            New y position [m] in the fake odometry frame.
        yaw
            New heading [rad].
        stamp_s
            Receive time [s]; None = the current clock time.

        """
        stamp = self.clock() if stamp_s is None else stamp_s
        self._sample = TimedPose(Pose2D(x, y, yaw), stamp, self.frame_id)

    def clear(self) -> None:
        """Forget the sample (simulates 'no odometry yet')."""
        self._sample = None

    def latest(self) -> TimedPose | None:
        """
        Return the stored sample (its stamp does not advance: it goes stale with the clock).

        Returns
        -------
        TimedPose | None
            Newest TimedPose, or None if no sample arrived yet.

        """
        return self._sample


class RecordingMotionBackend(MotionBackend):
    """MotionBackend that records everything and returns scripted statuses."""

    def __init__(self, status: BackendStatus = BackendStatus.RUNNING,
                 command: Twist2D = Twist2D(0.05, 0.0, 0.0)) -> None:
        """
        Create the backend.

        Parameters
        ----------
        status
            Status returned by update() while a goal is active.
        command
            Command reported as sent while RUNNING.

        """
        self.status = status
        self.command = command
        self.goals: list[Pose2D] = []
        self.updates: list[tuple[TimedPose, float]] = []
        self.stop_calls = 0
        self.commands: list[Twist2D] = []
        self.active = False

    def start(self, goal: Pose2D) -> None:
        """
        Record the goal and become active.

        Parameters
        ----------
        goal
            Base goal in the same frame as the PoseSource poses [m, rad].

        """
        self.goals.append(goal)
        self.active = True

    def update(self, pose: TimedPose, now_s: float) -> BackendUpdate:
        """
        Record the call; return IDLE without a goal, else the scripted status.

        Parameters
        ----------
        pose
            Latest measured pose sample from the PoseSource.
        now_s
            Current time [s] (monotonic).

        Returns
        -------
        BackendUpdate
            Outcome of this control cycle.

        """
        self.updates.append((pose, now_s))
        if not self.active:
            return BackendUpdate(BackendStatus.IDLE, ZERO_TWIST)
        if self.status is BackendStatus.RUNNING:
            self.commands.append(self.command)
            return BackendUpdate(self.status, self.command)
        self.active = False
        self.commands.append(ZERO_TWIST)
        return BackendUpdate(self.status, ZERO_TWIST, 'scripted' if
                             self.status is BackendStatus.FAILED else '')

    def stop(self) -> None:
        """Record a stop: a zero command is 'sent' and the goal is dropped."""
        self.stop_calls += 1
        self.commands.append(ZERO_TWIST)
        self.active = False

    def assert_zero_velocity_sent(self) -> None:
        """Assert that the last command sent was zero (raises AssertionError otherwise)."""
        assert self.commands, 'no command was sent at all'
        assert self.commands[-1].is_zero(), f'last command not zero: {self.commands[-1]}'


class RecordingPublisher:
    """Callable that records every Twist2D passed to it (CmdVelBackend publish function)."""

    def __init__(self) -> None:
        """Start with an empty record."""
        self.sent: list[Twist2D] = []

    def __call__(self, command: Twist2D) -> None:
        """
        Record one command.

        Parameters
        ----------
        command
            Command passed to the publish function.

        """
        self.sent.append(command)
